"""Compatibility exports. New code can use vehicle_dynamics_toolkit.network.can_codec."""

from .network.can_codec import (
    CAN_MESSAGES as CAN_MESSAGES,
    build_can_frame as build_can_frame,
    decode_signal as decode_signal,
    encode_signal as encode_signal,
    frame_bits as frame_bits,
    parse_can_frame as parse_can_frame,
)
