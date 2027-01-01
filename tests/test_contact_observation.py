"""Checks against independent circular kinematics and generalized work."""

import math

import pytest

from lab.contact_observation import constrained_ay
from lab.road_test import q7_proxy
from vehicle_dynamics_toolkit.planar import Motion, PlanarConfig, advance
from vehicle_dynamics_toolkit.simulation import DriverInput
from vehicle_dynamics_toolkit.vehicle import G


@pytest.mark.parametrize("yaw", [-0.01, 0.01])
@pytest.mark.parametrize("brake", [0.0, 0.1])
def test_fixed_steering_constraint(yaw, brake):
    car = q7_proxy()
    car.cd = car.rolling_coeff = 0
    cfg = PlanarConfig()
    speed = 0.1
    curvature = yaw / speed
    b = car.cg_to_rear
    q = Motion(0, 0, 0.4, speed, b * yaw, yaw)
    steer = math.atan(car.wheelbase * curvature)
    step = advance(car, cfg, q, DriverInput(0, brake, steer), 0, 0.02)
    # Kinetic energy = effective_mass * speed**2 / 2. Brake power is
    # evaluated at the two longitudinal wheel speeds, v/cos(delta) and v.
    effective_mass = (
        car.mass * (1 + (b * curvature) ** 2) + car.yaw_inertia * curvature**2
    )
    drag = (
        car.mass
        * G
        * 0.8
        * brake
        * (cfg.front_brake / math.cos(steer) + 1 - cfg.front_brake)
    )
    exact_v = speed - 0.02 * drag / effective_mass
    exact_ay = curvature * (exact_v**2 - b * drag / effective_mass)
    assert constrained_ay(car, cfg, step) == pytest.approx(exact_ay, abs=1e-7)
    assert abs(step.end.ay) > 9  # original generator is retained for comparison


@pytest.mark.parametrize(("vx", "vy"), [(0.1, 0.3), (0, 0), (10, 0)])
def test_no_inference_outside_two_axle_hold(vx, vy):
    car = q7_proxy()
    cfg = PlanarConfig()
    q = Motion(0, 0, 0, vx, vy, 0)
    step = advance(car, cfg, q, DriverInput(), 0, 0.02)
    assert constrained_ay(car, cfg, step) is None
    if vy:
        assert step.end.ay == pytest.approx(-G)


def test_mixed_contact_preserves_circle_and_rejects_load_transfer():
    car = q7_proxy()
    car.cd = car.rolling_coeff = 0
    speed, yaw = 0.35, 0.035
    state = Motion(0, 0, 0, speed, car.cg_to_rear * yaw, yaw)
    cmd = DriverInput(steer=math.atan(car.wheelbase * yaw / speed))
    cfg = PlanarConfig()
    step = advance(car, cfg, state, cmd, 0, 0.02)
    assert 0 < sum(c.duration for c in step.contacts) < step.dt
    assert constrained_ay(car, cfg, step) == pytest.approx(speed * yaw, abs=1e-6)
    transfer = PlanarConfig(rolling_cg_height=0.5)
    dynamic = advance(car, transfer, state, cmd, 0, 0.02)
    assert constrained_ay(car, transfer, dynamic) is None
