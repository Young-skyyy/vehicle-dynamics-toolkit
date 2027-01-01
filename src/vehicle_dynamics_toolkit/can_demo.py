# -*- coding: utf-8 -*-
"""
CAN 总线多 ECU 仿真器：ECU 报文生成、DBC 导出、ASC 日志、DTC 故障码
"""

from __future__ import annotations

import random
import math
import logging
from datetime import datetime
from typing import cast



from .diagnostics.uds import DTC_DATABASE, ECUDiagnosticServer, run_diagnostic_session, print_diagnostic_session
from .diagnostics.ecu import CoreECU
from .network.can_bus import CANBus, CANFrame
from .network.can_codec import frame_bits as calc_frame_bits


# Backward-compatible re-exports; encoding has no scenario/ECU dependency.
from .network.can_codec import (CAN_MESSAGES, encode_signal, decode_signal, build_can_frame,
                        parse_can_frame, _signal_bit_positions)

from .network.dbc import _SIGNAL_NAME_EN as _SIGNAL_NAME_EN, generate_dbc
from .diagnostics.frames import SignalUnavailable, generate_frame

logger = logging.getLogger(__name__)
VehicleECU = CoreECU


def simulate_can_bus(duration_s: float = 5, *, ecu: CoreECU | None = None,
                     bus: CANBus | None = None) -> dict:
    """模拟 CAN 总线运行 duration_s 秒，返回结构化数据。

    Returns:
        dict: {
            "duration_s": float,
            "total_messages": int,
            "frames": list[dict],
        }
    """
    if not math.isfinite(duration_s) or duration_s <= 0:
        raise ValueError("duration_s must be finite and positive")
    veh = ecu if ecu is not None else VehicleECU(clock=bus.clock if bus else None)
    bus = bus if bus is not None else CANBus(clock=veh.clock)
    veh.bind_clock(bus.clock)
    dt = 0.01  # 10ms 主循环步长
    total_steps = int(duration_s / dt)

    timers = {name: 0.0 for name in CAN_MESSAGES}
    frames = []

    def receive_frame(name: str, msg_def: dict, frame: CANFrame) -> None:
        frames.append({
            "time_s": round(frame.timestamp_s, 4),
            "id": frame.can_id,
            "name": name,
            "signals": parse_can_frame(list(frame.data), msg_def),
            "data": list(frame.data),
        })

    for name, msg_def in CAN_MESSAGES.items():
        can_id = cast(int, msg_def["id"])

        def receiver(frame: CANFrame, message_name: str = name,
                     definition: dict = msg_def) -> None:
            receive_frame(message_name, definition, frame)

        bus.subscribe(can_id, receiver)

    for step in range(total_steps):
        veh.update(dt)
        sim_time = veh.clock.now

        for name, msg_def in CAN_MESSAGES.items():
            timers[name] += dt * 1000  # 累计毫秒
            if timers[name] >= msg_def["cycle_ms"]:  # type: ignore[operator]
                timers[name] -= msg_def["cycle_ms"]  # type: ignore[operator]
                try:
                    frame_data = generate_frame(name, msg_def, veh, sim_time)
                except SignalUnavailable:
                    continue  # No invalid code in this frame. Other messages remain due.
                bus.send(CANFrame(cast(int, msg_def["id"]), bytes(frame_data), sim_time))

    return {
        "duration_s": duration_s,
        "total_messages": len(frames),
        "frames": frames,
    }


# 6. DTC 故障码仿真
# DTC_DATABASE 从 uds.py 统一导入（单一数据源）


def simulate_dtc_check(seed: int | None = 42) -> dict:
    """模拟诊断仪读取故障码，返回结构化数据。

    Args:
        seed: 随机种子，默认 42 保证可复现

    Returns:
        dict: {
            "active_codes": list[str],
            "details": list[dict],
        }
    """
    rng = random.Random(seed)
    active = rng.sample(list(DTC_DATABASE.keys()), k=rng.randint(0, 2))
    details = [{"code": code, "ecu": DTC_DATABASE[code]["ecu"],
                "desc": DTC_DATABASE[code]["desc"]} for code in active]

    return {
        "active_codes": active,
        "details": details,
    }


def simulate_can_bus_advanced(duration_s: float = 10, baudrate: int = 500000,
                               error_rate: float = 0.001,
                               asc_log: str | None = "can_log.asc", *,
                               ecu: CoreECU | None = None, bus: CANBus | None = None,
                               fault_seed: int | None = 42,
                               dbc_path: str | None = "simulated_ecu.dbc") -> dict:
    """增强版 CAN 仿真: 总线负载统计 + ASC 日志 + 错误帧注入

    Returns:
        dict: {"total_frames", "error_frames", "avg_load_pct", "bus_load_samples", "dbc_info"}
    """
    if (not math.isfinite(duration_s) or duration_s <= 0 or baudrate <= 0
            or not math.isfinite(error_rate) or not 0 <= error_rate <= 1):
        raise ValueError("positive duration/baudrate and error_rate in [0, 1] required")
    veh = ecu if ecu is not None else VehicleECU(clock=bus.clock if bus else None)
    bus = bus if bus is not None else CANBus(clock=veh.clock)
    veh.bind_clock(bus.clock)
    fault_rng = random.Random(fault_seed)
    dt = 0.01
    total_steps = int(duration_s / dt)
    timers = {name: 0.0 for name in CAN_MESSAGES}

    total_bits = 0
    total_frames = 0
    error_frames = 0
    bus_load_samples = []

    asc_lines = []
    if asc_log:
        asc_lines.append("date " + datetime.now().strftime("%a %b %d %H:%M:%S %Y"))
        asc_lines.append("base hex  timestamps absolute")
        asc_lines.append("internal events logged")
        asc_lines.append("// 模拟 ECU: EMS, BMS, ABS, TCU, BCM")
        asc_lines.append("Begin Triggerblock")

    last_report = -2.0
    frames_this_window = 0

    for step in range(total_steps):
        veh.update(dt)
        sim_time = veh.clock.now

        for name, msg_def in CAN_MESSAGES.items():
            timers[name] += dt * 1000
            if timers[name] >= msg_def["cycle_ms"]:  # type: ignore[operator]
                timers[name] -= msg_def["cycle_ms"]  # type: ignore[operator]

                try:
                    frame_data = generate_frame(name, msg_def, veh, sim_time)
                except SignalUnavailable:
                    continue  # No invalid code in this frame. Other messages remain due.
                # Fault RNG is separate from model and observation RNGs.
                is_error = fault_rng.random() < error_rate
                if is_error:
                    error_frames += 1
                    bus.inject_error("injected_error", sim_time, cast(int, msg_def["id"]))
                    frame_bit_count = 6  # 主动错误标志 = 6 dominant bits
                    if asc_log:
                        asc_lines.append(f"{sim_time:11.6f} 1  ErrorFrame      E")
                else:
                    bus.send(CANFrame(cast(int, msg_def["id"]), bytes(frame_data), sim_time))
                    frame_bit_count = calc_frame_bits(len(frame_data))
                    if asc_log:
                        data_hex = " ".join(f"{b:02X}" for b in frame_data)
                        asc_lines.append(
                            f"{sim_time:11.6f} 1  {msg_def['id']:>7d}             Rx   d 8 {data_hex}"
                        )

                total_bits += frame_bit_count
                total_frames += 1
                frames_this_window += 1

        # 每秒报告负载率
        if sim_time - last_report >= 1.0:
            load_pct = (total_bits / baudrate) / (sim_time + 0.001) * 100
            bus_load_samples.append((sim_time, load_pct))
            logger.info(
                "CAN 进度：t=%.2fs/%0.2fs, window_frames=%d, cumulative_load=%.2f%%",
                sim_time, duration_s, frames_this_window, load_pct,
            )
            frames_this_window = 0
            last_report = sim_time

    avg_load = (total_bits / baudrate) / duration_s * 100

    # 保存 ASC 日志
    if asc_log:
        asc_lines.append("End Triggerblock")
        with open(asc_log, "w", encoding="utf-8") as f:
            f.write("\n".join(asc_lines))
        logger.info("ASC 日志已写入：%s（%d 行）", asc_log, len(asc_lines))
    else:
        logger.info("ASC 日志已禁用")

    # 生成 DBC
    dbc_info = generate_dbc(dbc_path, baudrate) if dbc_path is not None else None

    return {
        "total_frames": total_frames,
        "error_frames": error_frames,
        "avg_load_pct": avg_load,
        "bus_load_samples": bus_load_samples,
        "dbc_info": dbc_info,
    }


if __name__ == "__main__":
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
        datefmt="%H:%M:%S",
    )
    logger.info("启动 CAN / ECU / UDS 演示")
    print("""
╔══════════════════════════════════════════════╗
║     CAN 总线多 ECU 仿真器                      ║
║     发动机 | BMS | ABS | 变速箱 | 车身         ║
╚══════════════════════════════════════════════╝
    """)

    # 场景 1：CAN 总线增强仿真（负载率 + ASC 日志 + 错误帧 + DBC 生成）
    result = simulate_can_bus_advanced(duration_s=10, error_rate=0.002)
    print(f"\n  CAN 增强仿真结果: {result['total_frames']} 帧 | "
          f"错误帧 {result['error_frames']} | 平均负载 {result['avg_load_pct']:.1f}%")
    dbc = result["dbc_info"]
    print(f"  DBC 文件: {dbc['filepath']} ({dbc['message_count']} 条报文, {dbc['baudrate']//1000}kbps)")

    # 场景 2：DTC 故障码扫描
    dtc_result = simulate_dtc_check()
    print(f"\n  DTC 故障码扫描")
    print(f"  {'-'*40}")
    if not dtc_result["active_codes"]:
        print("    无故障码（系统正常）")
    else:
        for d in dtc_result["details"]:
            print(f"    {d['code']} | {d['ecu']} | {d['desc']}")

    # 场景 3：UDS 诊断会话演示
    ems_server = ECUDiagnosticServer("EMS", {
        0x000C: 2500.0,   # 发动机转速
        0x000D: 60.0,     # 车速
        0x0005: 90.0,     # 冷却液温度
        0x0011: 35.0,     # 节气门位置
    })
    steps = run_diagnostic_session(ems_server)
    logger.info("UDS 诊断会话完成：%d 个步骤，当前会话=%s", len(steps), ems_server.session)
    print_diagnostic_session(steps, ems_server)
