"""Closed-loop steering at 100 Hz. Distances in metres, angles in radians."""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from typing import NamedTuple

import numpy as np

from ..lateral_dynamics import SLIP_SCREEN_DEG, calc_slip_angles
from ..planar import PlanarConfig
from ..simulation import DynamicsModel
from ..vehicle import G, calc_acceleration
from .tracking import (
    FloatArray,
    PursuitCommand,
    ReferencePath,
    SteeringActuator,
    SteeringLimits,
)

# Screening thresholds only. Neither represents a calibrated tire limit.
AY_SCREEN_G = 1.0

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
    if full_accel < 0 or full_accel <= coast_accel:
        raise ValueError("Insufficient drive to maintain cruise speed")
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
    target_x: float | None
    target_y: float | None
    command_rad: float = 0.0
    # State at time_s, produced by the preceding held steering input.
    lateral_acc_g: float | None = None
    axle_slip_deg: float | None = None


def s_curve(lane_shift_m: float = LANE_SHIFT_M, length: float = 30) -> FloatArray:
    """Join two straights with zero slope and curvature at both joins."""
    x = np.linspace(0.0, 150.0, 1501)
    progress = np.clip((x - BEND_START_M) / length, 0.0, 1.0)
    y = lane_shift_m * progress**3 * (10 + progress * (-15 + 6 * progress))
    return np.column_stack((x, y))


@dataclass(frozen=True)
class State:
    """Snapshot before the next command. Positive steering and yaw turn left."""

    time_s: float
    rear_x_m: float
    rear_y_m: float
    heading_rad: float
    speed_mps: float
    yaw_rate_rad_s: float
    wheelbase_m: float
    previous_steer_rad: float
    dt_s: float = TIME_STEP_S


@dataclass(frozen=True)
class PurePursuit:
    lookahead_m: float

    def __call__(self, state: State, path: ReferencePath) -> float:
        return self.command(state, path).steer_rad

    def command(self, state: State, path: ReferencePath) -> PursuitCommand:
        try:
            return path.pursue(
                state.rear_x_m,
                state.rear_y_m,
                state.heading_rad,
                state.wheelbase_m,
                self.lookahead_m,
            )
        except ValueError as exc:
            raise ValueError(
                f"Pure Pursuit at t={state.time_s:.3f} s, "
                f"rear=({state.rear_x_m:.6f}, {state.rear_y_m:.6f}) m: {exc}"
            ) from exc


@dataclass(frozen=True)
class BrakeSummary:
    """Totals over positive brake holds only. Positive speed drop means slowing."""

    duration_s: float
    requested_ns: float
    delivered_ns: float | None
    vx_drop_mps: float


def simulate(
    path: ReferencePath,
    controller: Callable[[State, ReferencePath], float | PursuitCommand],
    *,
    speed: float = SPEED_MPS,
    duration: float = 10,
    limits: SteeringLimits | None = None,
    planar: PlanarConfig | None = None,
    brake: Callable[[State], float] | None = None,
    on_braking: Callable[[BrakeSummary], None] | None = None,
) -> list[PathSample]:
    """Call controller(state, path) for a front-wheel angle in radians.

    The plant starts with its rear axle at (0, 0) facing +X. Supply a fresh
    controller per run if it keeps memory. The last command is logged only.
    With planar or a brake schedule, speed is initial only. Positive brake
    (0..1) cuts the fixed cruise throttle for that hold.
    on_braking receives one summary after a successful run. Delivery is
    unknown for legacy or unresolved braking, zero for no brake holds.
    Use limits=None for ideal steering, SteeringLimits() for the actuator.
    """
    if not all(math.isfinite(x) and x > 0 for x in (speed, duration)):
        raise ValueError("Speed and duration must be positive and finite")
    actuator = SteeringActuator(TIME_STEP_S, limits) if limits is not None else None
    model = DynamicsModel(initial_vx=speed, planar=planar)
    model.state.position_x = model.vehicle.cg_to_rear
    throttle = cruise_throttle(model)
    samples = []
    brake_steps = 0
    requested = drop = 0.0
    delivered: float | None = 0.0
    steps = round(duration / TIME_STEP_S)
    if steps < 1:
        raise ValueError("Duration must cover at least one step")
    steer = 0.0
    for step in range(steps + 1):
        rear_x, rear_y = rear_axle_position(model)
        state = State(
            model.state.t,
            rear_x,
            rear_y,
            model.state.heading,
            model.state.vx,
            model.state.yaw_rate,
            model.vehicle.wheelbase,
            steer,
        )
        _, projection, error = path.project(np.array([rear_x, rear_y]))
        target_x: float | None
        target_y: float | None
        slip = None
        if model.last_planar_step is not None:
            end = model.last_planar_step.end
            slip = math.degrees(max(abs(end.front.slip), abs(end.rear.slip)))
        elif step and model.state.vx > 0:
            angles = calc_slip_angles(
                model.vehicle, model.state.vx, model.state.vy, model.state.yaw_rate, steer
            )
            slip = math.degrees(max(map(abs, angles)))
        demand = controller(state, path)
        if isinstance(demand, PursuitCommand):
            angle = demand.steer_rad
            target_x, target_y = map(float, demand.target)
        else:
            angle = float(demand)
            target_x = target_y = None
        if not math.isfinite(angle):
            raise ValueError(f"Invalid steering at {state.time_s:.3f} s")
        steer = angle if actuator is None else actuator.step(angle)
        if abs(steer) > 0.7 or (
            planar is None and brake is None and abs(model.state.vx - speed) > 1e-6
        ):
            raise ValueError("Steering clipped or speed drift")
        sample = Sample(model.state.t, rear_x, error, steer, model.state.vx)
        samples.append(
            PathSample(
                sample,
                rear_y,
                float(projection[0]),
                model.state.heading,
                target_x,
                target_y,
                angle,
                model.state.ay / G if step else None,
                slip,
            )
        )
        if step < steps:
            pedal = brake(state) if brake is not None else 0.0
            if not 0 <= pedal <= 1:
                raise ValueError("Brake must be in [0, 1]")
            model.step(TIME_STEP_S, 0.0 if pedal else throttle, pedal, steer)
            if on_braking is not None and pedal:
                brake_steps += 1
                requested += pedal * model.vehicle.mass * G * 0.8 * TIME_STEP_S
                drop += state.speed_mps - model.state.vx
                result = model.last_planar_step
                if result is None or result.brake_impulse_ns is None:
                    delivered = None
                elif delivered is not None:
                    delivered += result.brake_impulse_ns
    if on_braking is not None:
        on_braking(BrakeSummary(brake_steps * TIME_STEP_S, requested, delivered, drop))
    return samples


def run(
    path: ReferencePath,
    lookahead_m: float,
    speed: float = SPEED_MPS,
    duration: float = 10,
    *,
    limits: SteeringLimits | None = None,
) -> list[PathSample]:
    """Keep the original lab's lookahead target coordinates in its traces."""
    return simulate(
        path,
        PurePursuit(lookahead_m).command,
        speed=speed,
        duration=duration,
        limits=limits,
    )


def metrics(
    samples: Sequence[PathSample], length: float = 30
) -> dict[str, float | bool | None]:
    """Screen full-trace peaks independently of the plant's force limits.

    Slip is the larger absolute axle angle. Missing linear-tire samples
    (e.g. legacy traces) leave the range warning unknown.
    """
    bend = [
        p.sample
        for p in samples
        if BEND_START_M <= p.reference_x_m < (BEND_START_M + length)
    ]
    after = [p.sample for p in samples if p.reference_x_m >= (BEND_START_M + length)]
    if not bend:
        raise ValueError("No samples inside the bend")
    settled = settling_time(after)
    peak_g = max((abs(p.lateral_acc_g) for p in samples if p.lateral_acc_g is not None), default=None)
    peak_slip = max((p.axle_slip_deg for p in samples if p.axle_slip_deg is not None), default=None)
    return {
        "peak_abs_ay_g": peak_g,
        "peak_abs_slip_deg": peak_slip,
        "linear_range_warning": None if peak_slip is None or peak_g is None else (
            peak_slip > SLIP_SCREEN_DEG or peak_g > AY_SCREEN_G
        ),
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
