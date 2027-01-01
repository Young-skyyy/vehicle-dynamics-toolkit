"""Deterministic fixed-step reference for the C++ ROS2 dynamics core.

SI units throughout; steering is the front-wheel angle. The default linear bicycle
model uses implicit stabilization below 1 m/s. Pass planar=PlanarConfig()
for the forward-running Python kernel described in docs/planar.md.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass

from .lateral_dynamics import calc_cornering_forces, calc_slip_angles, integrate_lateral
from .planar import Motion, PlanarConfig, PlanarStep, WheelForces, advance
from .vehicle import (
    MS_TO_KMH,
    Vehicle,
    _advance_speed,
    calc_acceleration,
    calc_resistance,
    get_engine_torque,
)


def reference_vehicle() -> Vehicle:
    """Defaults shared by the comparison cases and ROS2 node."""
    return Vehicle("RefSedan", 1500, 140, drag_coeff=0.30,
                   max_torque_nm=250, idle_rpm=800, max_rpm=6200,
                   gear_ratios=[3.55, 2.11, 1.42, 1.00, 0.78],
                   final_drive=4.06, wheel_radius_m=0.32, trans_efficiency=0.90,
                   wheelbase_m=2.65, cg_to_front_m=1.2,
                   cornering_stiffness_f=80000, cornering_stiffness_r=70000)


@dataclass
class DynamicsState:
    t: float = 0.0
    vx: float = 0.0
    ax: float = 0.0
    vy: float = 0.0
    ay: float = 0.0  # physical body-frame acceleration, dvy/dt + vx*yaw_rate
    yaw_rate: float = 0.0
    heading: float = 0.0
    position_x: float = 0.0  # inertial/world coordinates
    position_y: float = 0.0
    gear: int | None = 0
    engine_rpm: float | None = 0.0
    engine_torque: float | None = 0.0


@dataclass(frozen=True)
class DriverInput:
    """Physical driver command: throttle/brake 0..1, front-wheel steer radians."""
    throttle: float = 0.0
    brake: float = 0.0
    steer: float = 0.0

    def __post_init__(self) -> None:
        if (not all(math.isfinite(x) for x in (self.throttle, self.brake, self.steer))
                or not 0 <= self.throttle <= 1 or not 0 <= self.brake <= 1
                or abs(self.steer) > .7):
            raise ValueError("normalized finite throttle/brake and steering within +/-0.7 rad required")


def _product_error(a: float, b: float, product: float) -> float:
    """Low part of a*b, including on Python 3.10-3.12 without math.fma."""
    if hasattr(math, "fma"):
        return math.fma(a, b, -product)
    an, ad = a.as_integer_ratio()
    bn, bd = b.as_integer_ratio()
    pn, pd = product.as_integer_ratio()
    return (an * bn * pd - pn * ad * bd) / (ad * bd * pd)


class DynamicsModel:
    def __init__(self, vehicle: Vehicle | None = None, initial_vx: float = 0.0,
                 *, planar: PlanarConfig | None = None):
        if not math.isfinite(initial_vx) or initial_vx < 0:
            raise ValueError("initial_vx must be finite and non-negative")
        if planar is not None and not isinstance(planar, PlanarConfig):
            raise TypeError("planar must be a PlanarConfig or None")
        self._planar = planar
        self.last_planar_step: PlanarStep | None = None
        self.vehicle = vehicle or reference_vehicle()
        self.state = DynamicsState(vx=initial_vx)
        self._last_vx = initial_vx
        self._vx_tail = 0.0

    def step(self, dt: float, throttle: float, brake: float, steer: float) -> dict:
        if not all(math.isfinite(x) for x in (dt, throttle, brake, steer)) or not 0 < dt <= 0.1:
            raise ValueError("finite controls and 0 < dt <= 0.1 are required")
        throttle, brake = max(0.0, min(1.0, throttle)), max(0.0, min(1.0, brake))
        steer = max(-0.7, min(0.7, steer))
        return self.step_input(dt, DriverInput(throttle, brake, steer))

    def step_input(self, dt: float, command: DriverInput | WheelForces) -> dict:
        """Advance one hold with pedals or delivered wheel forces, never both."""
        if not 0 < dt <= 0.1 or not isinstance(command, (DriverInput, WheelForces)):
            raise ValueError("valid input and 0 < dt <= 0.1 required")
        s, car = self.state, self.vehicle
        if self._planar is None:
            self._advance_reference(dt, command)
        else:
            q = Motion(s.position_x, s.position_y, s.heading, s.vx, s.vy, s.yaw_rate)
            result = advance(car, self._planar, q, command, s.t, dt)
            s.position_x, s.position_y, s.heading, s.vx, s.vy, s.yaw_rate = result.end.state
            s.ax, s.ay = result.end.ax, result.end.ay
            self.last_planar_step = result
        if isinstance(command, WheelForces):
            # A wheel force does not identify gear, crank speed or engine torque.
            s.gear = s.engine_rpm = s.engine_torque = None
            s.t += dt
            return asdict(s)
        throttle = command.throttle
        s.gear = car.select_gear(s.vx * MS_TO_KMH) if s.vx > 0 else (1 if throttle > 0 else 0)
        raw_rpm = 0.0
        if s.gear:
            ratio = car.gear_ratios[s.gear - 1] * car.final_drive
            raw_rpm = s.vx * ratio * 60 / (2 * math.pi * car.wheel_radius)
            s.engine_rpm = max(car.idle_rpm, min(car.max_rpm, raw_rpm))
        else:
            s.engine_rpm = 0.0
        s.engine_torque = (0.0 if car.over_redline(raw_rpm) else
                           get_engine_torque(s.engine_rpm, throttle, car.torque_curve))
        s.t += dt
        return asdict(s)

    def _advance_reference(self, dt: float, command: DriverInput | WheelForces) -> None:
        s, car = self.state, self.vehicle
        old_vx, old_vy = s.vx, s.vy
        steer = command.steer
        if isinstance(command, WheelForces):
            if steer or s.vy or s.yaw_rate or s.vx <= 0:
                raise ValueError("legacy wheel forces require straight forward motion")
            ax = (command.front_fx_n + command.rear_fx_n - calc_resistance(car, s.vx)) / car.mass
            if not math.isfinite(ax) or s.vx + dt * ax <= 0:
                raise ValueError("wheel forces require a finite forward speed throughout")
        else:
            ax = calc_acceleration(car, s.vx, throttle=command.throttle, brake=command.brake)
        s.vx, distance = _advance_speed(s.vx, ax, dt)
        # Recover lost low bits across consecutive deceleration steps. At
        # cancellation they decide whether a positive speed really remains.
        dv = ax * dt
        tail = self._vx_tail if old_vx == self._last_vx else 0.0
        self._vx_tail = 0.0
        if ax < 0 and old_vx >= -dv:
            # FastTwoSum is exact here because old_vx >= abs(dv).
            low = (dv - (s.vx - old_vx)) + _product_error(ax, dt, dv) + tail
            corrected = max(0.0, s.vx + low)
            if corrected > 0:
                self._vx_tail = low - (corrected - s.vx)
            s.vx = corrected
        self._last_vx = s.vx
        s.ax = (s.vx - old_vx) / dt
        moving = min(dt, -old_vx / ax) if ax < 0 else dt
        self._advance_motion(old_vx, moving, distance, steer)
        if s.vx == 0:
            s.ay = -old_vy / dt
        else:
            af, ar = calc_slip_angles(car, s.vx, s.vy, s.yaw_rate, steer)
            fyf, fyr = calc_cornering_forces(car, af, ar)
            s.ay = (fyf + fyr) / car.mass

    def _advance_motion(self, start: float, moving: float, distance: float, steer: float) -> None:
        """Advance the bicycle and pose together on the ballistic speed ramp."""
        s = self.state
        # Resolve braking in 0.01 m/s increments, bounded even for custom forces.
        # Constant speed and acceleration retain the original single update.
        loss = max(0.0, start - s.vx)
        segments = min(64.0, loss * 100) if steer or s.vy or s.yaw_rate else 0.0
        count = max(1, math.ceil(segments))
        previous = 0.0
        u = start
        for i in range(count):
            # Keep existing nodes fixed when a fractional final segment appears.
            end = 1.0 if i + 1 == count else (i + 1) / segments
            h = moving * (end - previous)
            previous = end
            v = s.vx + loss * (1.0 - end)
            dx = distance if count == 1 else 0.5 * (u + v) * h
            y, r = s.vy, s.yaw_rate
            if v > 0:
                s.vy, s.yaw_rate = integrate_lateral(self.vehicle, v, y, r, steer, h)
            else:
                s.vy = s.yaw_rate = 0.0
            # Endpoint yaw accounts for v*h. Carry the incoming curvature
            # over the extra braking distance (u-v)*h/2, including a stop.
            turn = s.yaw_rate * h
            if u > v:
                turn += 0.5 * r * ((u - v) / u) * h
            mid = s.heading + 0.5 * turn
            dy = 0.5 * (y + s.vy) * h
            s.position_x += dx * math.cos(mid) - dy * math.sin(mid)
            s.position_y += dx * math.sin(mid) + dy * math.cos(mid)
            s.heading += turn
            u = v
