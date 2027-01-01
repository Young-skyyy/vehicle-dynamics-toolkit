"""Vehicle properties, resistive forces, powertrain and straight-line dynamics."""

from __future__ import annotations

import math

# Preserve the public vehicle module imports used by older callers.
from .following import acc_simulation, car_following_simulation, idm_acceleration  # noqa: F401
from .kinematics import KMH_TO_MS, MS_TO_KMH, _advance_speed, _validate_time_grid

# ═══════════════════════════════════════════════════
# 物理常量
# ═══════════════════════════════════════════════════

# 重力加速度 (m/s²)
G = 9.8

# 海平面标准空气密度 (kg/m³)
RHO_AIR = 1.225

# 默认滚动阻力系数（常量模型）
DEFAULT_ROLLING_COEFF = 0.015

# 每小时的秒数
SECONDS_PER_HOUR = 3600

# 每分钟的秒数
SECONDS_PER_MINUTE = 60

# 默认质心到前轴距离占轴距的比例（45%，典型前置前驱轿车）
DEFAULT_CG_FRONT_RATIO = 0.45


# ---- 发动机外特性扭矩曲线 ----

# 归一化扭矩曲线（以最大扭矩为 1.0）
# NA:   典型 2.0L 自然吸气汽油机，扭矩随转速先升后降
# Turbo: 涡轮增压汽油机，低转即可输出峰值扭矩平台，高转衰减更快
_NORMALIZED_TORQUE_NA = {
    800: 0.30, 1000: 0.50, 1500: 0.70, 2000: 0.86,
    2500: 0.93, 3000: 0.97, 3500: 1.00, 4000: 0.99,
    4500: 0.95, 5000: 0.88, 5500: 0.78, 6000: 0.67,
}
_NORMALIZED_TORQUE_TURBO = {
    800: 0.22, 1000: 0.40, 1500: 0.78, 1750: 0.92, 2000: 1.00,
    2500: 1.00, 3000: 0.97, 3500: 0.90, 4000: 0.82,
    4500: 0.72, 5000: 0.60, 5500: 0.50, 6000: 0.40,
}


def _make_default_torque_curve(max_torque_nm: float, idle_rpm: float = 800,
                                max_rpm: float = 6000,
                                engine_type: str = "na") -> dict[float, float]:
    """从归一化曲线 + 最大扭矩生成外特性扭矩曲线 (rpm → Nm)。"""
    tq_map = _NORMALIZED_TORQUE_NA if engine_type == "na" else _NORMALIZED_TORQUE_TURBO
    # Match the native plant even for fractional limits and torque ratings.
    curve: dict[float, float] = {rpm: ratio * max_torque_nm for rpm, ratio in tq_map.items()
             if idle_rpm <= rpm <= max_rpm}
    for endpoint in (idle_rpm, max_rpm):
        closest = min(tq_map, key=lambda rpm: abs(rpm - endpoint))
        curve[endpoint] = tq_map[closest] * max_torque_nm
    return dict(sorted(curve.items()))


def _interp_torque_curve(rpm: float, curve: dict[float, float]) -> float:
    """在扭矩曲线中线性插值，返回对应转速的扭矩 (Nm)。"""
    rpms = list(curve.keys())
    if rpm <= rpms[0]:
        return curve[rpms[0]]
    if rpm >= rpms[-1]:
        return curve[rpms[-1]]
    for i in range(len(rpms) - 1):
        if rpms[i] <= rpm <= rpms[i + 1]:
            t = (rpm - rpms[i]) / (rpms[i + 1] - rpms[i])
            return curve[rpms[i]] + t * (curve[rpms[i + 1]] - curve[rpms[i]])
    return curve[rpms[-1]]  # fallback


def get_engine_torque(rpm: float, throttle: float,
                      torque_curve: dict[float, float]) -> float:
    """返回发动机在当前转速和油门开度下的输出扭矩 (Nm)。

    Args:
        rpm:          发动机转速
        throttle:     油门开度 0~1
        torque_curve: 外特性扭矩曲线 {rpm: torque_Nm}
    """
    rpms = list(torque_curve.keys())
    rpm = max(rpms[0], min(rpm, rpms[-1]))
    max_tq = _interp_torque_curve(rpm, torque_curve)
    return max(0.0, min(1.0, throttle)) * max_tq


class Vehicle:
    """一辆车的物理参数 + 动力总成参数"""

    def __init__(self,
                 name: str,
                 mass_kg: float,
                 power_kw: float,
                 drag_coeff: float = 0.3,
                 frontal_area_m2: float = 2.2,
                 max_torque_nm: float = 180,
                 idle_rpm: float = 800,
                 max_rpm: float = 6000,
                 gear_ratios: list[float] | None = None,
                 final_drive: float = 4.0,
                 wheel_radius_m: float = 0.32,
                 trans_efficiency: float = 0.90,
                 fuel_density_gl: float = 740,
                 fuel_type: str = "gasoline",
                 torque_curve: dict[float, float] | None = None,
                 engine_type: str = "na",  # "na"=自然吸气 / "turbo"=涡轮增压
                 # 横向动力学参数
                 wheelbase_m: float | None = None,
                 cg_to_front_m: float | None = None,
                 cornering_stiffness_f: float | None = None,
                 cornering_stiffness_r: float | None = None,
                 yaw_inertia: float | None = None,
                 # Pacejka 魔术公式轮胎参数（前轴）
                 pacejka_B_f: float | None = None,
                 pacejka_C_f: float | None = None,
                 pacejka_D_f: float | None = None,
                 pacejka_E_f: float | None = None,
                 # Pacejka 魔术公式轮胎参数（后轴）
                 pacejka_B_r: float | None = None,
                 pacejka_C_r: float | None = None,
                 pacejka_D_r: float | None = None,
                 pacejka_E_r: float | None = None):
        positive = (mass_kg, power_kw, max_torque_nm, idle_rpm, max_rpm, final_drive,
                    wheel_radius_m, trans_efficiency, fuel_density_gl)
        optional = (wheelbase_m, cg_to_front_m, cornering_stiffness_f, cornering_stiffness_r,
                    yaw_inertia, pacejka_B_f, pacejka_C_f, pacejka_D_f,
                    pacejka_B_r, pacejka_C_r, pacejka_D_r)
        if any(not math.isfinite(v) or v <= 0 for v in positive) or any(
            v is not None and (not math.isfinite(v) or v <= 0) for v in optional
        ):
            raise ValueError("vehicle dimensions, ratings and stiffness must be positive and finite")
        if any(not math.isfinite(v) or v < 0 for v in (drag_coeff, frontal_area_m2)):
            raise ValueError("drag coefficient and area must be finite and non-negative")
        if any(v is not None and not math.isfinite(v) for v in (pacejka_E_f, pacejka_E_r)):
            raise ValueError("finite tire curvature factors required")
        if trans_efficiency > 1 or idle_rpm >= max_rpm or engine_type not in ("na", "turbo"):
            raise ValueError("invalid powertrain parameters")
        if cg_to_front_m is not None and cg_to_front_m >= (wheelbase_m or 2.65):
            raise ValueError("center of gravity must lie between axles")
        if gear_ratios is not None and (not gear_ratios or any(
            not math.isfinite(g) or g <= 0 for g in gear_ratios
        )):
            raise ValueError("positive finite gear ratios required")
        if torque_curve is not None and (not torque_curve or any(
            not math.isfinite(rpm) or rpm < 0 or not math.isfinite(torque) or torque < 0
            for rpm, torque in torque_curve.items()
        )):
            raise ValueError("non-negative finite torque curve required")
        self.name: str = name
        self.mass: float = mass_kg
        self.power: float = power_kw * 1000          # 发动机功率（W）
        self.cd: float = drag_coeff
        self.area: float = frontal_area_m2
        self.rolling_coeff: float = DEFAULT_ROLLING_COEFF
        # 动力总成参数
        self.max_torque: float = max_torque_nm       # 发动机最大扭矩（Nm）
        self.idle_rpm: float = idle_rpm
        self.max_rpm: float = max_rpm
        self.gear_ratios: list[float] = list(gear_ratios) if gear_ratios is not None else [3.55, 2.11, 1.42, 1.00, 0.78]
        self.final_drive: float = final_drive        # 主减速比
        self.wheel_radius: float = wheel_radius_m    # 轮胎滚动半径（m）
        self.trans_efficiency: float = trans_efficiency  # 传动效率
        self.fuel_density: float = fuel_density_gl   # 燃油密度（g/L），汽油 740，柴油 840
        self.fuel_type: str = fuel_type
        # 发动机外特性扭矩曲线 {rpm: Nm}，未提供时根据 max_torque 自动生成
        self.torque_curve: dict[float, float] = (
            dict(sorted(torque_curve.items())) if torque_curve is not None else
            _make_default_torque_curve(max_torque_nm, idle_rpm, max_rpm, engine_type)
        )
        # 横向动力学参数
        self.wheelbase: float = wheelbase_m or 2.65          # 轴距（m），典型轿车
        self.cg_to_front: float = cg_to_front_m or self.wheelbase * DEFAULT_CG_FRONT_RATIO  # 质心到前轴距离（m）
        self.cg_to_rear: float = self.wheelbase - self.cg_to_front         # 质心到后轴距离（m）
        # 侧偏刚度 magnitude（N/rad），存储正值。侧向力公式 Fy = -Cα × α，负号在 calc_cornering_forces 中体现
        self.cornering_stiffness_f: float = cornering_stiffness_f or 80000
        self.cornering_stiffness_r: float = cornering_stiffness_r or 70000
        # 横摆转动惯量（kg·m²），估算公式 Iz ≈ m × a × b
        self.yaw_inertia: float = yaw_inertia or self.mass * self.cg_to_front * self.cg_to_rear
        # ---- Pacejka 魔术公式轮胎参数 ----
        # 参数推导方法：
        #   小侧偏角时 dFy/dα = B·C·D（Pacejka 线性区斜率）。
        #   令其等于 cornering_stiffness（线性侧偏刚度），得 B = Cα / (C·D)。
        #   C 取 1.3（乘用车轮胎典型值），D 取轴荷（峰值侧向力的物理上界）。
        #   例如：Cα=80000, C=1.3, D=_Wf_axle≈8360 → B=80000/(1.3×8360)=7.36
        #   此方法保证小侧偏角区与线性轮胎模型一致，但 E=0 意味着未拟合
        #   大侧偏角区曲率——牺牲了峰值区域的精度。若需精确拟合，需轮胎台架
        #   测试数据（FSAE TTC dataset）通过最小二乘求 B/C/D/E 四参数。
        # 参考:
        #   Pacejka, H.B. (2006). Tyre and Vehicle Dynamics, 2nd ed. §4.3
        #   Gillespie, T.D. (1992). Fundamentals of Vehicle Dynamics. SAE, Ch.2
        # 估计前后轴荷
        _Wf_axle = self.mass * G * self.cg_to_rear / self.wheelbase
        _Wr_axle = self.mass * G * self.cg_to_front / self.wheelbase
        self.pacejka_C_f: float = pacejka_C_f or 1.3
        self.pacejka_D_f: float = pacejka_D_f or _Wf_axle
        self.pacejka_B_f: float = pacejka_B_f or (self.cornering_stiffness_f / (self.pacejka_C_f * self.pacejka_D_f))
        self.pacejka_E_f: float = pacejka_E_f or 0.0
        self.pacejka_C_r: float = pacejka_C_r or 1.3
        self.pacejka_D_r: float = pacejka_D_r or _Wr_axle
        self.pacejka_B_r: float = pacejka_B_r or (self.cornering_stiffness_r / (self.pacejka_C_r * self.pacejka_D_r))
        self.pacejka_E_r: float = pacejka_E_r or 0.0

    def over_redline(self, rpm: float) -> bool:
        # Allow roundoff at the exact speed boundary, including km/h conversion.
        return rpm > self.max_rpm * (1 + 1e-12)

    def select_gear(self, speed_kmh: float) -> int:
        """根据车速选择合适档位（简化的经济性换挡策略）"""
        if not math.isfinite(speed_kmh) or speed_kmh < 0:
            raise ValueError("speed must be finite and non-negative")
        if speed_kmh == 0:
            return 0
        speed_ms = speed_kmh * KMH_TO_MS
        # 目标发动机转速 1500-2500 RPM 为经济区间
        target_rpm = 2000
        # No eligible gear: slip at launch, retain the tallest ratio at overspeed.
        tallest = min(self.gear_ratios)
        top_rpm = speed_ms * tallest * self.final_drive * 60 / (2 * math.pi * self.wheel_radius)
        if self.over_redline(top_rpm):
            return self.gear_ratios.index(tallest) + 1
        best_gear = 1
        best_diff = float("inf")
        for g, ratio in enumerate(self.gear_ratios, start=1):
            rpm = speed_ms * ratio * self.final_drive / (2 * math.pi * self.wheel_radius) * 60
            # 不能低于怠速，不能高于红线
            if rpm < self.idle_rpm or self.over_redline(rpm):
                continue
            diff = abs(rpm - target_rpm)
            if diff < best_diff:
                best_diff = diff
                best_gear = g
        return best_gear

    def __repr__(self) -> str:
        return f"{self.name} ({self.mass}kg, {self.power/1000:.0f}kW)"


# 三辆预置车辆的懒加载缓存（避免 import 时的参数计算开销）
_VEHICLE_CACHE: dict[str, Vehicle] = {}


def _init_default_vehicles():
    """首次访问时创建三辆预置 Vehicle 实例。"""
    _VEHICLE_CACHE["car_sedan"] = Vehicle(
        "普通轿车", 1500, 100, drag_coeff=0.28,
        max_torque_nm=180, idle_rpm=800, max_rpm=6200,
        gear_ratios=[3.55, 2.11, 1.42, 1.00, 0.78],
        final_drive=4.06, wheel_radius_m=0.32, trans_efficiency=0.90,
        fuel_density_gl=740, fuel_type="gasoline",
        wheelbase_m=2.65, cg_to_front_m=1.2,
        cornering_stiffness_f=80000, cornering_stiffness_r=70000,
    )
    _VEHICLE_CACHE["car_suv"] = Vehicle(
        "SUV", 2000, 140, drag_coeff=0.35, frontal_area_m2=2.7,
        max_torque_nm=250, idle_rpm=700, max_rpm=6000,
        gear_ratios=[3.83, 2.36, 1.55, 1.00, 0.79],
        final_drive=3.89, wheel_radius_m=0.36, trans_efficiency=0.88,
        fuel_density_gl=740, fuel_type="gasoline",
        wheelbase_m=2.75, cg_to_front_m=1.3,
        cornering_stiffness_f=90000, cornering_stiffness_r=75000,
    )
    _VEHICLE_CACHE["car_truck"] = Vehicle(
        "重型卡车", 15000, 300, drag_coeff=0.65, frontal_area_m2=7.0,
        max_torque_nm=1000, idle_rpm=600, max_rpm=4000,
        gear_ratios=[5.50, 3.20, 1.90, 1.00, 0.73],
        final_drive=4.30, wheel_radius_m=0.52, trans_efficiency=0.85,
        fuel_density_gl=840, fuel_type="diesel",
        wheelbase_m=5.0, cg_to_front_m=2.5,
        cornering_stiffness_f=200000, cornering_stiffness_r=180000,
    )


def get_default_vehicles() -> dict[str, Vehicle]:
    """返回三辆预置车辆 dict，首次调用时创建。"""
    if not _VEHICLE_CACHE:
        _init_default_vehicles()
    return dict(_VEHICLE_CACHE)


# 模块级类型声明（供 IDE/类型检查器识别），运行时通过 __getattr__ 懒加载
car_sedan: Vehicle
car_suv: Vehicle
car_truck: Vehicle


def __getattr__(name: str):
    """模块级懒加载：首次访问 car_sedan/car_suv/car_truck 时才创建实例。"""
    if name in ("car_sedan", "car_suv", "car_truck"):
        if not _VEHICLE_CACHE:
            _init_default_vehicles()
        return _VEHICLE_CACHE[name]
    raise AttributeError(f"module 'vehicle' has no attribute '{name}'")


def rolling_coeff_dynamic(speed_ms: float) -> float:
    """SAE J2263 滑行阻力: μ(v) = f₀ + f₁·(v/100) + f₄·(v/100)⁴"""
    v = speed_ms * MS_TO_KMH            # m/s → km/h
    f0 = 0.010                    # 截距项
    f1 = 0.005                    # 速度一次项
    f4 = 0.002                    # 速度四次项
    return f0 + f1 * (v / 100) + f4 * (v / 100) ** 4


def calc_resistance(vehicle: Vehicle, speed_ms: float, dynamic_rr: bool = False) -> float:
    """计算总阻力(N): 滚动阻力 + 空气阻力, dynamic_rr 切换 SAE J2263 动态模型"""
    if dynamic_rr:
        coeff = rolling_coeff_dynamic(speed_ms)
    else:
        coeff = vehicle.rolling_coeff

    rolling = coeff * vehicle.mass * G

    # 空气阻力：F = 0.5 × ρ × Cd × A × v²
    aero = 0.5 * RHO_AIR * vehicle.cd * vehicle.area * speed_ms ** 2

    return rolling + aero


def calc_wheel_force(vehicle: Vehicle, speed_ms: float,
                     throttle: float = 1.0,
                     gear_override: int = 0) -> float:
    """计算轮端驱动力 (N)：发动机扭矩 → 变速箱 → 主减速器 → 车轮。

    Args:
        vehicle:      车辆对象
        speed_ms:     当前车速 (m/s)
        throttle:     油门开度 0~1，默认 1.0（全油门）
        gear_override: 强制档位，0 = 自动选档
    """
    if not math.isfinite(speed_ms) or speed_ms < 0:
        raise ValueError("speed_ms must be finite and non-negative")
    speed_kmh = speed_ms * MS_TO_KMH
    if not math.isfinite(throttle):
        raise ValueError("finite throttle required")
    if type(gear_override) is not int or gear_override < 0:
        raise ValueError("gear_override must be zero or a positive gear number")
    gear = gear_override if gear_override > 0 else vehicle.select_gear(speed_kmh)
    # Simplified slipping clutch: first gear and idle torque at standstill.
    # This supplies launch torque without inventing a nonzero initial speed.
    if gear == 0 and throttle > 0:
        gear = 1
    if gear == 0:
        return 0.0
    if gear > len(vehicle.gear_ratios):
        raise ValueError("gear_override exceeds the available gears")

    gear_ratio = vehicle.gear_ratios[gear - 1]
    total_ratio = gear_ratio * vehicle.final_drive

    # 发动机转速
    wheel_rps = speed_ms / (2 * math.pi * vehicle.wheel_radius)
    engine_rpm = wheel_rps * total_ratio * 60

    # 扭矩查曲线
    if vehicle.over_redline(engine_rpm):
        return 0.0
    # Slipping clutch below idle, including custom curves with sub-idle knots.
    engine_torque = get_engine_torque(max(vehicle.idle_rpm, engine_rpm), throttle, vehicle.torque_curve)

    # 轮端扭矩和驱动力
    wheel_torque = engine_torque * total_ratio * vehicle.trans_efficiency
    return wheel_torque / vehicle.wheel_radius


def calc_acceleration(vehicle: Vehicle, speed_ms: float,
                      throttle: float = 1.0,
                      gear_override: int = 0, brake: float = 0.0) -> float:
    """计算车辆在当前速度下的加速度（m/s²）。

    基于发动机扭矩曲线 + 变速箱速比，替代原来简化的 P=Fv 模型。
    """
    resistance = calc_resistance(vehicle, speed_ms)
    wheel_force = calc_wheel_force(vehicle, speed_ms, throttle, gear_override)
    if not math.isfinite(brake):
        raise ValueError("finite brake required")
    brake_force = max(0.0, min(1.0, brake)) * vehicle.mass * G * 0.8
    acceleration = (wheel_force - resistance - brake_force) / vehicle.mass
    # Resistive forces cannot propel a stationary car backwards.
    return max(0.0, acceleration) if speed_ms == 0 else acceleration


def simulate_acceleration(vehicle: Vehicle, target_speed_kmh: float = 100,
                          dt: float = 0.1, max_time_s: float = 120) -> dict:
    """从静止全油门加速；status 明确区分 reached_target 和 timeout。

    起步采用怠速扭矩 + 简化滑动离合器，不代表实车起步标定。
    """
    _validate_time_grid(dt, max_time_s)
    if not math.isfinite(target_speed_kmh) or target_speed_kmh < 0:
        raise ValueError("target_speed_kmh must be finite and non-negative")
    target = target_speed_kmh * KMH_TO_MS
    speed = 0.0
    distance = 0.0
    time_elapsed = 0.0
    # This sprint benchmark deliberately holds each gear to 92% redline.
    # The real-time plant uses the economy selector, even at full throttle.
    gear = 1
    shift_rpm = vehicle.max_rpm * 0.92  # 92% 红线换挡

    time_series: list[float] = [0.0]
    speed_series: list[float] = [0.0]
    acc_series: list[float] = [calc_acceleration(vehicle, 0.0)]
    dist_series: list[float] = [0.0]

    while speed < target and time_elapsed < max_time_s - 1e-12:
        # 计算当前档位下的发动机转速
        total_ratio = vehicle.gear_ratios[gear - 1] * vehicle.final_drive
        wheel_rps = speed / (2 * math.pi * vehicle.wheel_radius)
        engine_rpm = wheel_rps * total_ratio * 60

        # 到达换挡转速且还有更高档位 → 升档
        if engine_rpm >= shift_rpm and gear < len(vehicle.gear_ratios):
            gear += 1

        acc = calc_acceleration(vehicle, speed, throttle=1.0, gear_override=gear)
        h = min(dt, max_time_s - time_elapsed)
        if acc > 0:
            h = min(h, (target - speed) / acc)
        speed, step_distance = _advance_speed(speed, acc, h)
        distance += step_distance
        time_elapsed += h
        if abs(speed - target) < 1e-10:
            speed = target

        time_series.append(round(time_elapsed, 2))
        speed_series.append(round(speed * MS_TO_KMH, 2))
        acc_series.append(round(acc, 4))
        dist_series.append(round(distance, 2))

    return {
        "time": time_series,
        "speed_kmh": speed_series,
        "acc_ms2": acc_series,
        "distance_m": dist_series,
        "elapsed_s": round(time_elapsed, 1),
        "total_dist_m": round(distance, 1),
        "reached_target": speed >= target,
        "status": "reached_target" if speed >= target else "timeout",
    }


def calc_braking_distance(speed_kmh: float, friction_coeff: float = 0.7,
                          reaction_time: float = 1.5) -> tuple[float, float, float]:
    """计算制动总距离 = 反应距离 + 制动距离"""
    speed_ms = speed_kmh * KMH_TO_MS

    # 反应距离 = 速度 × 反应时间
    reaction_dist = speed_ms * reaction_time

    # 制动距离 = v² / (2 × μ × g)
    braking_dist = speed_ms ** 2 / (2 * friction_coeff * G)

    total = reaction_dist + braking_dist
    return reaction_dist, braking_dist, total


def calc_grade_power(vehicle: Vehicle, speed_ms: float, grade_percent: float = 5) -> float:
    """爬坡功率: m·g·sin(θ)·v (W)"""
    grade_rad = math.atan(grade_percent / 100)
    grade_force = vehicle.mass * G * math.sin(grade_rad)
    return grade_force * speed_ms


def calc_power_to_weight(vehicle: Vehicle) -> tuple[float, float]:
    """比功率 = 发动机最大功率 / 整车质量 (W/kg)"""
    watt_per_kg = vehicle.power / vehicle.mass
    kw_per_ton = watt_per_kg  # W/kg == kW/ton（因为 1 kW / 1000 kg = 1 W/kg）
    return watt_per_kg, kw_per_ton


def calc_aero_drag_power(vehicle: Vehicle, speed_ms: float) -> float:
    """风阻功率 0.5·ρ·Cd·A·v³ (W)"""
    aero_force = 0.5 * RHO_AIR * vehicle.cd * vehicle.area * speed_ms ** 2
    return aero_force * speed_ms


def calc_power_breakdown(vehicle: Vehicle, speed_kmh: float = 100,
                         grade_percent: float = 5) -> dict:
    """车辆在指定工况下的各功率分解，返回结构化数据。"""
    speed_ms = speed_kmh * KMH_TO_MS

    rolling_power_const = vehicle.rolling_coeff * vehicle.mass * G * speed_ms
    rolling_power_dyn = rolling_coeff_dynamic(speed_ms) * vehicle.mass * G * speed_ms
    aero_power = calc_aero_drag_power(vehicle, speed_ms)
    grade_power = calc_grade_power(vehicle, speed_ms, grade_percent)
    total_resistance_power = rolling_power_const + aero_power + grade_power
    total_dyn = rolling_power_dyn + aero_power + grade_power
    wpk, kpt = calc_power_to_weight(vehicle)

    return {
        "vehicle_name": vehicle.name,
        "speed_kmh": speed_kmh,
        "grade_percent": grade_percent,
        "engine_max_power_w": vehicle.power,
        "power_to_weight_wpk": wpk,
        "power_to_weight_kpt": kpt,
        "rolling_power_const_w": rolling_power_const,
        "rolling_power_dyn_w": rolling_power_dyn,
        "aero_power_w": aero_power,
        "grade_power_w": grade_power,
        "total_power_const_w": total_resistance_power,
        "total_power_dyn_w": total_dyn,
        "power_utilization_pct": total_resistance_power / vehicle.power * 100,
    }


def calc_braking_table() -> list[dict]:
    """计算不同车速下的制动距离，返回结构化数据。"""
    results: list[dict] = []
    for v in [30, 50, 60, 80, 100, 120]:
        rd, bd, td = calc_braking_distance(v)
        results.append({
            "speed_kmh": v,
            "reaction_dist_m": round(rd, 1),
            "braking_dist_m": round(bd, 1),
            "total_dist_m": round(td, 1),
        })
    return results
