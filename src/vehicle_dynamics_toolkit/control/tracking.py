"""Rear-axle Pure Pursuit and a fixed-step front-wheel actuator, in SI units."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

FloatArray = NDArray[np.float64]


def steering_to_target(
    target_dx: float, target_dy: float, heading_rad: float, wheelbase_m: float
) -> float:
    """Return the front-wheel angle for a world-frame displacement from the rear axle."""
    if wheelbase_m <= 0 or not all(
        map(math.isfinite, (target_dx, target_dy, heading_rad, wheelbase_m))
    ):
        raise ValueError("Expected finite geometry and a positive wheelbase")
    target_left = -math.sin(heading_rad) * target_dx + math.cos(heading_rad) * target_dy
    distance_squared = target_dx**2 + target_dy**2
    if distance_squared == 0:
        raise ValueError("The target cannot coincide with the rear axle")
    curvature = 2 * target_left / distance_squared
    return math.atan(wheelbase_m * curvature)


@dataclass(frozen=True)
class PursuitCommand:
    steer_rad: float
    lateral_error_m: float
    projection: FloatArray
    target: FloatArray


class ReferencePath:
    """Directed polyline with signed left-positive errors and first forward exit."""

    def __init__(self, points: FloatArray):
        self.points = np.array(points, dtype=float, copy=True)
        if (
            self.points.ndim != 2
            or self.points.shape[1] != 2
            or len(self.points) < 2
            or not np.isfinite(self.points).all()
        ):
            raise ValueError("Expected at least two finite XY points")
        self.segments = np.diff(self.points, axis=0)
        self.lengths_squared = np.einsum("ij,ij->i", self.segments, self.segments)
        if np.any(self.lengths_squared == 0):
            raise ValueError("Adjacent targets must be distinct")
        for arr in self.points, self.segments, self.lengths_squared:
            arr.setflags(write=False)

    def project(self, position: FloatArray) -> tuple[int, FloatArray, float]:
        if np.shape(position) != (2,) or not np.isfinite(position).all():
            raise ValueError("Expected a finite rear axle XY position")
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
        return index, projections[index].copy(), error

    def lookahead_target(
        self,
        position: FloatArray,
        index: int,
        projection: FloatArray,
        lookahead_m: float,
    ) -> FloatArray:
        if not math.isfinite(lookahead_m) or lookahead_m <= 0:
            raise ValueError("Lookahead must be positive and finite")
        radius_squared = lookahead_m**2
        distance_squared = np.dot(projection - position, projection - position)
        if distance_squared >= radius_squared:
            raise ValueError(
                "The rear axle is outside the lookahead distance from the path "
                f"(segment {index}, distance={math.sqrt(distance_squared):.9g} m, "
                f"required < {lookahead_m:g} m)"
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

    def pursue(
        self,
        rear_x_m: float,
        rear_y_m: float,
        heading_rad: float,
        wheelbase_m: float,
        lookahead_m: float,
    ) -> PursuitCommand:
        """Compute projection, lookahead and unconstrained command for a pose."""
        position = np.array([rear_x_m, rear_y_m])
        index, projection, error = self.project(position)
        target = self.lookahead_target(position, index, projection, lookahead_m)
        dx, dy = target - position
        steer_rad = steering_to_target(dx, dy, heading_rad, wheelbase_m)
        return PursuitCommand(steer_rad, error, projection, target)


@dataclass(frozen=True)
class SteeringLimits:
    """Illustrative front-wheel constraints for sensitivity testing."""

    delay_s: float = 0.04
    lag_s: float = 0.05
    max_angle_rad: float = math.radians(12)
    max_rate_rad_s: float = math.radians(45)

    def __post_init__(self) -> None:
        if not all(
            map(
                math.isfinite,
                (self.delay_s, self.lag_s, self.max_angle_rad, self.max_rate_rad_s),
            )
        ):
            raise ValueError("Steering parameters must be finite")
        if (
            min(self.delay_s, self.lag_s) < 0
            or self.max_angle_rad <= 0
            or self.max_rate_rad_s <= 0
        ):
            raise ValueError(
                "Expected nonnegative delay and lag and positive angle and rate limits"
            )


class SteeringActuator:
    """A sampled delay, angle stop, first-order lag and final slew limiter."""

    def __init__(self, dt_s: float, limits: SteeringLimits = SteeringLimits()):
        if not math.isfinite(dt_s) or dt_s <= 0:
            raise ValueError("Expected positive finite time step")
        delay_steps = round(limits.delay_s / dt_s)
        if not math.isclose(delay_steps * dt_s, limits.delay_s, rel_tol=1e-12):
            raise ValueError("Delay must be a whole number of time steps")
        self._delay: deque[float] = deque([0.0] * delay_steps)
        self._alpha = -math.expm1(-dt_s / limits.lag_s) if limits.lag_s else 1.0
        self._max_step = dt_s * limits.max_rate_rad_s
        self._stop = limits.max_angle_rad
        self._angle = 0.0

    def step(self, command_rad: float) -> float:
        """Return the angle held over the next interval, starting from zero history."""
        if not math.isfinite(command_rad):
            raise ValueError("Expected a finite steering request")
        self._delay.append(command_rad)
        requested = self._delay.popleft()
        target = max(-self._stop, min(self._stop, requested))
        change = self._alpha * (target - self._angle)
        self._angle += max(-self._max_step, min(self._max_step, change))
        return self._angle
