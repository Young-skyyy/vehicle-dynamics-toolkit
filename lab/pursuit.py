"""Rear-axle Pure Pursuit on a quintic lane change. All quantities in SI."""

from __future__ import annotations

import math
from collections.abc import Sequence
from typing import NamedTuple

import numpy as np
from numpy.typing import NDArray

from vehicle_dynamics_toolkit.simulation import DynamicsModel
from vehicle_dynamics_toolkit.vehicle import calc_acceleration

SPEED_MPS = 8.0
TIME_STEP_S = 0.01
SETTLING_BAND_M = 0.05


class Sample(NamedTuple):
    time_s: float
    rear_x_m: float
    lateral_error_m: float
    front_steer_rad: float
    speed_mps: float


def steering_to_target(
    target_dx: float, target_dy: float, heading_rad: float, wheelbase_m: float
) -> float:
    target_left = -math.sin(heading_rad) * target_dx + math.cos(heading_rad) * target_dy
    distance_squared = target_dx**2 + target_dy**2
    curvature = 2 * target_left / distance_squared
    return math.atan(wheelbase_m * curvature)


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
FloatArray = NDArray[np.float64]


class PathSample(NamedTuple):
    sample: Sample
    rear_y_m: float
    reference_x_m: float
    heading: float
    target_x: float
    target_y: float


def s_curve(lane_shift_m: float = LANE_SHIFT_M, length: float = 30) -> FloatArray:
    """Join two straights with zero slope and curvature at both joins."""
    x = np.linspace(0.0, 150.0, 1501)
    progress = np.clip((x - BEND_START_M) / length, 0.0, 1.0)
    y = lane_shift_m * progress**3 * (10 + progress * (-15 + 6 * progress))
    return np.column_stack((x, y))


class ReferencePath:
    def __init__(self, points: FloatArray):
        self.points = points
        self.segments = np.diff(points, axis=0)
        self.lengths_squared = np.einsum("ij,ij->i", self.segments, self.segments)

    def project(self, position: FloatArray) -> tuple[int, FloatArray, float]:
        offsets = position - self.points[:-1]
        fractions = np.einsum("ij,ij->i", offsets, self.segments) / self.lengths_squared
        projections = (
            self.points[:-1] + np.clip(fractions, 0.0, 1.0)[:, None] * self.segments
        )
        residuals = position - projections
        distances_squared = np.einsum("ij,ij->i", residuals, residuals)
        index = int(np.argmin(distances_squared))
        tangent_x, tangent_y = self.segments[index]
        offset_x, offset_y = residuals[index]
        cross = tangent_x * offset_y - tangent_y * offset_x
        error = math.copysign(math.sqrt(distances_squared[index]), cross)
        return index, projections[index], error

    def lookahead_target(
        self,
        position: FloatArray,
        index: int,
        projection: FloatArray,
        lookahead_m: float,
    ) -> FloatArray:
        radius_squared = lookahead_m**2
        if np.dot(projection - position, projection - position) >= radius_squared:
            raise ValueError(
                "The rear axle is outside the lookahead distance from the path"
            )

        # Start from the closest point and look forward for the first circle exit.
        candidates = self.points[index + 1 :] - position
        distances_squared = np.einsum("ij,ij->i", candidates, candidates)
        exits = np.flatnonzero(distances_squared >= radius_squared)
        if not exits.size:
            raise ValueError(
                "The reference path ends before the lookahead circle exits"
            )
        end_index = index + 1 + int(exits[0])
        start = projection if end_index == index + 1 else self.points[end_index - 1]
        segment = self.points[end_index] - start
        offset = start - position
        a = float(np.dot(segment, segment))
        b = float(np.dot(offset, segment))
        c = float(np.dot(offset, offset)) - radius_squared
        fraction = (-b + math.sqrt(b**2 - a * c)) / a
        return start + fraction * segment


def run(
    path: ReferencePath,
    lookahead_m: float,
    speed: float = SPEED_MPS,
    duration: float = 10,
) -> list[PathSample]:
    model = DynamicsModel(initial_vx=speed)
    model.state.position_x = model.vehicle.cg_to_rear
    throttle = cruise_throttle(model)
    samples = []
    steps = round(duration / TIME_STEP_S)
    for step in range(steps + 1):
        rear_x, rear_y = rear_axle_position(model)
        position = np.array([rear_x, rear_y])
        index, projection, error = path.project(position)
        target_dx, target_dy = (
            path.lookahead_target(position, index, projection, lookahead_m) - position
        )
        steer = steering_to_target(
            target_dx, target_dy, model.state.heading, model.vehicle.wheelbase
        )
        if abs(steer) > 0.7 or abs(model.state.vx - speed) > 1e-6:
            raise ValueError("Steering clipped or speed drift")
        sample = Sample(model.state.t, rear_x, error, steer, model.state.vx)
        samples.append(
            PathSample(
                sample,
                rear_y,
                float(projection[0]),
                model.state.heading,
                rear_x + target_dx,
                rear_y + target_dy,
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
