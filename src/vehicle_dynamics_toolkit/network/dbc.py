"""Export the signal definitions without running an ECU or a bus."""

from .can_codec import CAN_MESSAGES

# 中文信号名 -> DBC 规范要求的 ASCII 信号名（DBC 只支持英文/数字/下划线）
_SIGNAL_NAME_EN = {
    "节气门位置": "ThrottlePos",
    "发动机转速": "EngineRPM",
    "冷却液温度": "CoolantTemp",
    "车速": "VehicleSpeed",
    "进气歧管压力": "IntakePressure",
    "总电压": "PackVoltage",
    "电流": "PackCurrent",
    "最高单体温度": "CellTempMax",
    "最低单体温度": "CellTempMin",
    "左前轮速": "WheelFL",
    "右前轮速": "WheelFR",
    "左后轮速": "WheelRL",
    "右后轮速": "WheelRR",
    "当前档位": "GearPos",
    "变速箱油温": "TransOilTemp",
    "输出轴转速": "OutputShaftRPM",
    "左前门": "DoorFL",
    "右前门": "DoorFR",
    "左后门": "DoorRL",
    "右后门": "DoorRR",
    "近光灯": "LowBeam",
    "远光灯": "HighBeam",
    "转向灯": "TurnSignal",
    "后备箱": "Trunk",
}

# 7. DBC 文件生成器
# DBC 文件格式：Vector CAN 数据库标准，CANoe / CANalyzer 直接读取。


def generate_dbc(filepath: str = "simulated_ecu.dbc", baudrate: int = 500000) -> dict:
    """从 CAN_MESSAGES 生成标准 DBC 文件"""
    # ECU → 报文映射
    _MSG_TO_ECU = {
        "EngineData": "EMS",
        "BatteryStatus": "BMS",
        "ABS_WheelSpeed": "ABS",
        "Transmission": "TCU",
        "BodyControl": "BCM",
    }
    nodes = sorted(set(_MSG_TO_ECU.values()))

    lines = []
    lines.append('VERSION ""\n')
    lines.append("\nNS_ : \n\tNS_DESC_\n\tCM_\n\tBA_DEF_\n\tBA_\n\tVAL_\n")
    lines.append("\nBS_:\n")

    # BU_: 节点列表
    lines.append(f"\nBU_: {' '.join(nodes)}\n")

    for msg_name, msg_def in CAN_MESSAGES.items():
        can_id = msg_def["id"]
        dlc = 8
        transmitter = _MSG_TO_ECU.get(msg_name, "ECU")
        lines.append(f"\nBO_ {can_id} {msg_name}: {dlc} {transmitter}")

        for sig in msg_def["signals"]:  # type: ignore[attr-defined]
            sig_name = _SIGNAL_NAME_EN.get(sig["name"], sig["name"].replace(" ", "_"))
            start = sig["start"]
            length = sig["len"]
            # DBC: @0 = Motorola (大端), @1 = Intel (小端)
            byte_order = "0" if sig.get("byte_order", "motorola") == "motorola" else "1"
            signed = "-" if sig["offset"] < 0 else "+"
            scale = sig["scale"]
            offset = sig["offset"]
            min_val = 0
            max_val = round((1 << length) - 1)
            unit = sig["unit"] if sig["unit"] else ""
            receivers = (
                ",".join(n for n in nodes if n != transmitter)
                if len(nodes) > 1
                else "Vector__XXX"
            )

            lines.append(
                f" SG_ {sig_name} : {start}|{length}@{byte_order}{signed} "
                f'({scale},{offset}) [{min_val}|{max_val}] "{unit}"  {receivers}'
            )

    # 周期属性
    lines.append('\nBA_DEF_ SG_ "GenMsgCycleTime" INT 0 65535;')
    lines.append('BA_DEF_DEF_ "GenMsgCycleTime" 0;')
    for msg_name, msg_def in CAN_MESSAGES.items():
        lines.append(
            f'BA_ "GenMsgCycleTime" BO_ {msg_def["id"]} {msg_def["cycle_ms"]};'
        )

    with open(filepath, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))

    return {
        "filepath": filepath,
        "message_count": len(CAN_MESSAGES),
        "baudrate": baudrate,
    }
