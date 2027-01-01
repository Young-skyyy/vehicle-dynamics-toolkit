"""Compatibility imports for the original vehicle lab."""

from vehicle_dynamics_toolkit.control.closed_loop import (
    BEND_START_M,
    DEFAULT_LIMITS,
    LANE_SHIFT_M,
    SETTLING_BAND_M,
    SPEED_MPS,
    TIME_STEP_S,
    PathSample,
    Sample,
    compare_steering,
    cruise_throttle,
    metrics,
    rear_axle_position,
    run,
    s_curve,
    settling_time,
)
from vehicle_dynamics_toolkit.control.tracking import (
    FloatArray,
    ReferencePath,
    SteeringActuator,
    SteeringLimits,
    steering_to_target,
)

__all__ = [
    "BEND_START_M",
    "DEFAULT_LIMITS",
    "LANE_SHIFT_M",
    "SETTLING_BAND_M",
    "SPEED_MPS",
    "TIME_STEP_S",
    "FloatArray",
    "PathSample",
    "ReferencePath",
    "Sample",
    "SteeringActuator",
    "SteeringLimits",
    "compare_steering",
    "cruise_throttle",
    "metrics",
    "rear_axle_position",
    "run",
    "s_curve",
    "settling_time",
    "steering_to_target",
]
