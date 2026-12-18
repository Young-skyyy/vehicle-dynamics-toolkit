"""Rear-axle Pure Pursuit on a quintic lane change. All quantities in SI."""

from __future__ import annotations

import math
from collections.abc import Sequence
from typing import NamedTuple

import numpy as np

from vehicle_dynamics_toolkit.simulation import DynamicsModel
from vehicle_dynamics_toolkit.tracking import (
    FloatArray,
    ReferencePath,
    SteeringActuator,
    SteeringLimits,
    steering_to_target,  # noqa: F401 - retained for existing lab imports
)
from vehicle_dynamics_toolkit.vehicle import calc_acceleration

DEFAULT_LIMITS = SteeringLimits()
SPEED_MPS = 8.0
TIME_STEP_S = 0.01
SETTLING_BAND_M = 0.05


class Sample(NamedTuple):
    time_s: float
    rear_x_m: float
    lateral_error_m: float
    front_steer_rad: float
    speed_mps: float


def rear_axle_position(model: DynamicsModel) -> tuple[float, float]:
    state = model.state
    offset = model.vehicle.cg_to_rear
    return (
        state.position_x - offset * math.cos(state.heading),
        state.position_y - offset * math.sin(state.heading),
    )


def cruise_throttle(model: DynamicsModel) -> float:
    coast_accel = calc_acceleration(model.vehicle, model.state.vx, throttle=0.0)
    full_accel = calc_acceleration(model.vehicle, model.state.vx, throttle=1.0)
    return -coast_accel / (full_accel - coast_accel)


def settling_time(samples: Sequence[Sample]) -> float | None:
    """Return the first sampled time after which the error stays in band."""
    last_outside = next(
        (
            i
            for i in range(len(samples) - 1, -1, -1)
            if abs(samples[i].lateral_error_m) > SETTLING_BAND_M
        ),
        -1,
    )
    first_inside = last_outside + 1
    return samples[first_inside].time_s if first_inside < len(samples) else None


LANE_SHIFT_M = 3.5
BEND_START_M = 12.0


class PathSample(NamedTuple):
    sample: Sample
    rear_y_m: float
    reference_x_m: float
    heading: float
    target_x: float
    target_y: float
    command_rad: float = 0.0


def s_curve(lane_shift_m: float = LANE_SHIFT_M, length: float = 30) -> FloatArray:
    """Join two straights with zero slope and curvature at both joins."""
    x = np.linspace(0.0, 150.0, 1501)
    progress = np.clip((x - BEND_START_M) / length, 0.0, 1.0)
    y = lane_shift_m * progress**3 * (10 + progress * (-15 + 6 * progress))
    return np.column_stack((x, y))


def run(
    path: ReferencePath,
    lookahead_m: float,
    speed: float = SPEED_MPS,
    duration: float = 10,
    *,
    limits: SteeringLimits | None = None,
) -> list[PathSample]:
    """Each run starts with a fresh physical state and zero actuator history."""
    actuator = SteeringActuator(TIME_STEP_S, limits) if limits is not None else None
    model = DynamicsModel(initial_vx=speed)
    model.state.position_x = model.vehicle.cg_to_rear
    throttle = cruise_throttle(model)
    samples = []
    steps = round(duration / TIME_STEP_S)
    for step in range(steps + 1):
        rear_x, rear_y = rear_axle_position(model)
        demand = path.pursue(
            rear_x, rear_y, model.state.heading, model.vehicle.wheelbase, lookahead_m
        )
        steer = (
            demand.steer_rad if actuator is None else actuator.step(demand.steer_rad)
        )
        if abs(steer) > 0.7 or abs(model.state.vx - speed) > 1e-6:
            raise ValueError("Steering clipped or speed drift")
        sample = Sample(
            model.state.t, rear_x, demand.lateral_error_m, steer, model.state.vx
        )
        samples.append(
            PathSample(
                sample,
                rear_y,
                float(demand.projection[0]),
                model.state.heading,
                float(demand.target[0]),
                float(demand.target[1]),
                demand.steer_rad,
            )
        )
        if step < steps:
            model.step(TIME_STEP_S, throttle, 0.0, steer)
    return samples


def metrics(
    samples: Sequence[PathSample], length: float = 30
) -> dict[str, float | None]:
    bend = [
        p.sample
        for p in samples
        if BEND_START_M <= p.reference_x_m < (BEND_START_M + length)
    ]
    after = [p.sample for p in samples if p.reference_x_m >= (BEND_START_M + length)]
    if not bend:
        raise ValueError("No samples inside the bend")
    settled = settling_time(after)
    return {
        "bend_rmse_m": math.sqrt(sum(p.lateral_error_m**2 for p in bend) / len(bend)),
        "bend_peak_m": max(abs(p.lateral_error_m) for p in bend),
        "steer_peak_deg": math.degrees(
            max(abs(p.sample.front_steer_rad) for p in samples)
        ),
        "after_bend_settle_s": settled - after[0].time_s
        if settled is not None
        else None,
    }


def compare_steering(
    path: ReferencePath,
    lookahead_m: float,
    speed: float,
    length: float,
    limits: SteeringLimits = DEFAULT_LIMITS,
) -> tuple[list[PathSample], list[PathSample]]:
    """Paired, independently closed-loop runs, in ideal then constrained order."""
    if (
        not math.isfinite(speed)
        or speed <= 0
        or not math.isfinite(length)
        or length <= 0
    ):
        raise ValueError("Expected positive finite speed and bend length")
    duration = (BEND_START_M + length) / speed + 5
    return run(path, lookahead_m, speed, duration), run(
        path, lookahead_m, speed, duration, limits=limits
    )
