"""Load-proportional braking is a demand policy, not a post-limit correction."""

import math

import pytest

from vehicle_dynamics_toolkit.planar import Motion, PlanarConfig, WheelForces, evaluate
from vehicle_dynamics_toolkit.planar_contact import patches
from vehicle_dynamics_toolkit.simulation import (
    DriverInput,
    DynamicsModel,
    reference_vehicle,
)
from vehicle_dynamics_toolkit.vehicle import calc_wheel_force

W = 14700
Q = Motion(0, 0, 0, 12, 0, 0)


@pytest.mark.parametrize("height", [0, 0.55])
@pytest.mark.parametrize("pedal,mu", [(0.4, 0.45), (1, 0.45), (1, 0)])
def test_straight_solution(height, pedal, mu):
    cfg = PlanarConfig(front_brake="load", mu=mu, rolling_cg_height=height)
    model = DynamicsModel(initial_vx=12, planar=cfg)
    model.step(0.01, 0, pedal, 0)
    result = model.last_planar_step
    force = W * min(0.8 * pedal, mu)
    n = (1.45 * W + height * force) / 2.65
    for axle, normal in [(result.end.front, n), (result.end.rear, W - n)]:
        assert axle.normal == pytest.approx(normal)
        assert axle.requested_x == pytest.approx(-0.8 * pedal * normal)
        assert axle.fx == pytest.approx(-force * normal / W)
    assert result.brake_impulse_ns == pytest.approx(0.01 * force)


@pytest.mark.parametrize("sign", [-1, 1])
@pytest.mark.parametrize("throttle", [0, 0.3])
def test_steer_projection_and_mixed_demand(sign, throttle):
    c = reference_vehicle()
    cfg = PlanarConfig(
        front_brake="load", mu=0.45, rolling_cg_height=0.55, front_drive=0.7
    )
    q = Q._replace(vy=-0.1 * sign, r=0.15 * sign)
    d = sign * 0.12
    e = evaluate(c, cfg, q, DriverInput(throttle, 0.9, d))
    drive = calc_wheel_force(c, 12, throttle)
    f, z = e.front, e.rear
    for axle, share in [(f, 0.7), (z, 0.3)]:
        assert axle.requested_x == pytest.approx(
            share * drive - 0.9 * 0.8 * axle.normal
        )
        assert math.hypot(axle.fx, axle.fy) <= 0.45 * axle.normal + 1e-8
    x = math.cos(d) * f.fx - math.sin(d) * f.fy + z.fx
    assert abs(2.65 * f.normal - 1.45 * W + 0.55 * x) < 1e-8
    if not throttle:
        assert f.scale < 1 and z.scale < 1
        assert -(f.fx + z.fx) < 0.45 * W


def test_contact_limits_use_trial_load_and_do_not_claim_brake_delivery():
    c = reference_vehicle()
    cfg = PlanarConfig(front_brake="load", rolling_cg_height=0.55)
    f, z = patches(c, cfg, Q, DriverInput(0, 0.25, 0), 9000)
    assert f.lower == pytest.approx(-1800)
    assert z.lower == pytest.approx(-1140)
    model = DynamicsModel(initial_vx=0.1, planar=cfg)
    model.step(0.01, 0, 0.25, 0)
    assert model.last_planar_step.contacts
    assert model.last_planar_step.brake_impulse_ns is None
    e = model.last_planar_step.end
    assert e.front.requested_x == pytest.approx(-0.2 * e.front.normal)


def test_delivered_force_bypasses_policy():
    u = WheelForces(-3000, -1000, 0.08)

    def solve(split):
        return evaluate(
            reference_vehicle(),
            PlanarConfig(front_brake=split, rolling_cg_height=0.55),
            Q,
            u,
        )

    assert solve("load") == solve(0.22)


def test_conservative_slope_boundary_is_explicit():
    with pytest.raises(ValueError, match="front_brake"):
        PlanarConfig(front_brake="auto")
    cfg = PlanarConfig(front_brake="load", mu=0.3, rolling_cg_height=1.6)
    with pytest.raises(ValueError, match="unique"):
        evaluate(reference_vehicle(), cfg, Q, DriverInput(0, 1, 0))
