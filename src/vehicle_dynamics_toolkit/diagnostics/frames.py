"""Take an ECU observation and encode the requested CAN payload."""

from ..network.can_codec import build_can_frame
from .ecu import CoreECU


class SignalUnavailable(ValueError):
    """The message layout has no invalid code for a missing plant signal."""


def _gen_engine_data(veh, sim_time):
    """EMS 发动机数据信号值"""
    if veh.rpm is None:
        raise SignalUnavailable("EngineData requires engine RPM")
    return [
        veh.throttle,
        veh.rpm,
        veh.coolant_temp,
        veh.speed,
        veh.signal_rng.randint(30, 50),
    ]


def _gen_battery_status(veh, sim_time):
    """BMS 电池状态信号值"""
    return [
        veh.soc,
        veh.signal_rng.uniform(350, 400),
        veh.signal_rng.uniform(-10, 50),
        veh.signal_rng.uniform(25, 35),
        veh.signal_rng.uniform(22, 30),
    ]


def _gen_abs_wheel_speed(veh, sim_time):
    """ABS 四轮轮速信号值"""
    base = veh.speed
    return [
        base + veh.signal_rng.uniform(-0.5, 0.5),
        base + veh.signal_rng.uniform(-0.5, 0.5),
        base + veh.signal_rng.uniform(-0.3, 0.3),
        base + veh.signal_rng.uniform(-0.3, 0.3),
    ]


def _gen_transmission(veh, sim_time):
    """TCU 变速箱状态信号值"""
    if veh.gear is None or veh.rpm is None:
        raise SignalUnavailable("Transmission requires gear and engine RPM")
    return [veh.gear, veh.coolant_temp + 10, veh.rpm]


def _gen_body_control(veh, sim_time):
    """BCM 车身控制信号值（0=关闭 1=打开 2=故障 3=无效）"""
    return [
        0,
        0,
        0,
        0,  # 四门关闭
        1 if sim_time > 2 else 0,  # 近光灯（2秒后开启）
        0,
        0,  # 远光/转向灯关
        0,  # 后备箱关
    ]


# ECU 名称 → 信号生成函数 映射表
_FRAME_GENERATORS = {
    "EngineData": _gen_engine_data,
    "BatteryStatus": _gen_battery_status,
    "ABS_WheelSpeed": _gen_abs_wheel_speed,
    "Transmission": _gen_transmission,
    "BodyControl": _gen_body_control,
}


def generate_frame(name, msg_def, veh, sim_time):
    """根据 ECU 类型和当前车辆状态，生成 8 字节 CAN 数据帧。

    通过 _FRAME_GENERATORS 字典 dispatch 到对应信号生成函数，
    新增 ECU 只需添加函数 + 字典条目。
    """
    if isinstance(veh, CoreECU):
        veh.prepare_observation()
    generator = _FRAME_GENERATORS.get(name)
    if generator is None:
        raise ValueError(f"未知的 ECU 消息类型: {name}")
    signal_values = generator(veh, sim_time)
    return build_can_frame(msg_def, signal_values)
