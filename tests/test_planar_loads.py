"""Optional rolling-stage load transfer. Heights are synthetic, in metres."""

import math

import pytest

from vehicle_dynamics_toolkit.planar import Motion, PlanarConfig, evaluate
from vehicle_dynamics_toolkit.simulation import (
    DriverInput,
    DynamicsModel,
    reference_vehicle,
)


def car():
    c = reference_vehicle()
    c.cd = c.rolling_coeff = 0
    return c


@pytest.mark.parametrize("brake,mu,decel", [(0, 1, 0), (0.25, 1, 1.96), (1, 0.3, 2.94), (1, 0, 0)])
def test_straight_pitch_balance(brake, mu, decel):
    e = evaluate(car(), PlanarConfig(mu=mu, rolling_cg_height=0.55),
                 Motion(0, 0, 0, 20, 0, 0), DriverInput(0, brake, 0))
    assert e.ax == pytest.approx(-decel)
    assert e.front.normal == pytest.approx(1500 * (9.8 * 1.45 + decel * 0.55) / 2.65)
    assert e.front.normal + e.rear.normal == pytest.approx(14700)
    assert e.ay == e.moment == 0


def test_single_saturated_front_and_drive_reversal():
    # Front-only braking: D = mu * (W*b + H*D) / L.
    cfg = PlanarConfig(mu=0.5, front_brake=1, rolling_cg_height=0.55)
    q = Motion(0, 0, 0, 15, 0, 0)
    e = evaluate(car(), cfg, q, DriverInput(0, 1, 0))
    assert -e.fx == pytest.approx(0.5 * 14700 * 1.45 / (2.65 - 0.5 * 0.55))
    drive = evaluate(car(), cfg, q, DriverInput(0.5, 0, 0))
    assert drive.fx > 0
    assert drive.front.normal < 14700 * 1.45 / 2.65
    assert drive.front.normal * 2.65 + drive.fx * 0.55 == pytest.approx(14700 * 1.45)


# Fixed circle states and independent scalar-root reference at 60% front braking.
CIRCLES = {
    15: (-0.146788107968779, 0.200009576103475, 0.036984406995607),
    20: (-0.541044872018042, 0.222303521115696, 0.031865059475280),
    30: (-1.094034118718032, 0.150099709414519, 0.015719543926698),
}


@pytest.mark.parametrize("speed,mu,height,share", [
    (15, 0.8, 0.510231799750, 0.613638197151),
    (15, 0.55, 0.373391843649, 0.638961051457),
    (20, 0.8, 0.264190636645, 0.719067049332),
    (20, 0.55, 0.303946756548, 0.659276385220),
    (30, 0.8, 0.210436652733, 0.745523757825),
    (30, 0.55, 0.260251281462, 0.670464991297),
])
def test_yaw_sign_boundaries(speed, mu, height, share):
    vy, r, steer = CIRCLES[speed]
    q = Motion(0, 0, 0, speed, vy, r)
    u = DriverInput(0, 0.8 if mu == 0.8 else 1, steer)

    def moment(h, split):
        e = evaluate(car(), PlanarConfig(mu=mu, front_brake=split, rolling_cg_height=h), q, u)
        f, z = e.front, e.rear
        assert abs(f.normal * 2.65 + h * e.fx - 14700 * 1.45) < 1e-8
        assert abs(2610 * e.derivative.r - 1.2 * f.body_y + 1.45 * z.body_y) < 1e-8
        for axle in (f, z):
            assert math.hypot(axle.fx, axle.fy) <= mu * axle.normal + 1e-8
        return e.moment

    assert abs(moment(height, 0.6)) < 1e-7
    assert moment(height - 0.001, 0.6) < 0 < moment(height + 0.001, 0.6)
    assert abs(moment(0.55, share)) < 1e-7
    assert moment(0.55, share + 0.001) < 0 < moment(0.55, share - 0.001)


def test_rolling_trajectory_and_contact_balance():
    cfg = PlanarConfig(mu=0.8, rolling_cg_height=0.55)
    model = DynamicsModel(car(), 20, planar=cfg)
    s = model.state
    s.vy, s.yaw_rate, steer = CIRCLES[20]
    for _ in range(50):
        model.step(0.02, 0, 0.8, steer)
    assert (s.position_x, s.position_y, s.heading, s.yaw_rate) == pytest.approx(
        (17.010701354, 1.532407341, 0.327498719, 0.447259203), abs=1e-5)
    u = DriverInput(0, 0.8, steer)
    q = Motion(0, 0, 0, 0.1, 0, 0)
    for speed in (0.1, 0.4, 0.8):
        e = evaluate(car(), cfg, q._replace(vx=speed), u)
        assert abs(2.65 * e.front.normal - 14700 * 1.45 + 0.55 * e.fx) < 1e-7
        assert e.front.normal + e.rear.normal == pytest.approx(14700)
        for axle in (e.front, e.rear):
            assert math.hypot(axle.fx, axle.fy) <= cfg.mu * axle.normal + 1e-8


def test_transfer_domain():
    for h in (-1, math.inf, math.nan):
        with pytest.raises(ValueError, match="rolling_cg_height"):
            PlanarConfig(rolling_cg_height=h)
    m = DynamicsModel(car(), 20, planar=PlanarConfig(rolling_cg_height=1.2))
    with pytest.raises(ValueError, match="CG offsets"):
        m.step(0.02, 0, 1, 0)
    assert m.state.t == 0 and m.state.vx == 20
