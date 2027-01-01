"""Compatibility exports. New code can use vehicle_dynamics_toolkit.diagnostics.uds_can."""

from .diagnostics.uds_can import (
    CANBus as CANBus,
    CANDiagnosticTester as CANDiagnosticTester,
    CANFrame as CANFrame,
    CoreECU as CoreECU,
    FlowControlFlag as FlowControlFlag,
    FrameType as FrameType,
    IsoTPChannel as IsoTPChannel,
    IsoTPReceiver as IsoTPReceiver,
    VirtualECUNode as VirtualECUNode,
    parse_frame as parse_frame,
    segment_payload as segment_payload,
)
