"""Planar verification independent of the R10 lateral and speed steppers."""

import cmath
import math
from dataclasses import asdict

import pytest

from vehicle_dynamics_toolkit.planar import Motion, PlanarConfig, evaluate
from vehicle_dynamics_toolkit.simulation import (
    DriverInput,
    DynamicsModel,
    reference_vehicle,
)


def model(speed=12, **kwargs):
    car = reference_vehicle()
    car.cd = car.rolling_coeff = 0
    return DynamicsModel(car, speed, planar=PlanarConfig(**kwargs))


def test_free_rotating_body_has_constant_world_momentum():
    m = model(mu=0)
    s = m.state
    s.vy, s.yaw_rate, s.heading = 1, 0.4, -0.2
    velocity = complex(12, 1) * cmath.exp(-0.2j)
    for _ in range(10):
        m.step(0.1, 0, 0, 0)
    assert s.heading == pytest.approx(0.2)
    assert s.ax == s.ay == 0
    assert abs(complex(s.position_x, s.position_y) - velocity) < 1e-10
    assert abs(complex(s.vx, s.vy) * cmath.exp(1j * s.heading) - velocity) < 1e-10
    assert m.last_planar_step.end.sensor(1, 0) == pytest.approx((-0.16, 0))


def test_straight_braking_and_atomic_invalid_step():
    m = model(5)
    for _ in range(10):
        m.step(0.1, 0, 0.5, 0)
    assert m.state.vx == pytest.approx(1.08)
    assert m.state.position_x == pytest.approx(3.04)
    assert m.state.position_y == m.state.heading == m.state.yaw_rate == 0
    m.step(0.1, 0, 0.5, 0)
    assert m.state.vx == pytest.approx(0.688)
    before, history = asdict(m.state), m.last_planar_step
    with pytest.raises(ValueError):
        m.step(0.1, 0, float("nan"), 0)
    assert asdict(m.state) == before and m.last_planar_step is history
    with pytest.raises(ValueError):
        model(-1)


def test_axle_rotation_allocation_and_power():
    car = reference_vehicle()
    q = Motion(0, 0, 0.25, 12, 0.5, -0.15)
    u = DriverInput(0.7, 0.2, 0.18)
    e = evaluate(car, PlanarConfig(front_drive=1, front_brake=0, mu=0.45), q, u)
    assert e.front.requested_x > 0
    assert e.rear.requested_x == pytest.approx(-2352)
    assert e.front.normal + e.rear.normal == pytest.approx(car.mass * 9.8)
    assert e.front.scale < 1
    power = -e.resistance * q.vx
    for axle, offset, angle in ((e.front, 1.2, u.steer), (e.rear, -1.45, 0)):
        assert math.hypot(axle.fx, axle.fy) <= axle.limit + 1e-10
        speed = complex(q.vx, q.vy + offset * q.r) * cmath.exp(-1j * angle)
        power += axle.fx * speed.real + axle.fy * speed.imag
    assert e.power == pytest.approx(power)
    assert e.ax == pytest.approx(e.derivative.vx - q.vy * q.r)
    assert e.ay == pytest.approx(e.derivative.vy + q.vx * q.r)
    assert e.sensor(1, 2) == pytest.approx(
        (e.ax - 2 * e.derivative.r - q.r**2, e.ay + e.derivative.r - 2 * q.r**2)
    )


def test_combined_limit_symmetry_impulse_and_work():
    left, right = model(mu=0.5), model(mu=0.5)
    impulse, angular, work = 0j, 0.0, 0.0
    for _ in range(50):
        a = left.step(0.02, 0, 0.8, 0.22)
        b = right.step(0.02, 0, 0.8, -0.22)
        for name in ("vx", "ax", "position_x"):
            assert a[name] == b[name]
        for name in ("vy", "ay", "yaw_rate", "position_y", "heading"):
            assert a[name] == -b[name]
        step = left.last_planar_step
        assert step.min_scale < 1
        assert math.hypot(a["ax"], a["ay"]) <= 4.9 + 1e-12
        assert (a["ax"], a["ay"]) == step.end.sensor()
        impulse += complex(step.impulse_x, step.impulse_y)
        angular += step.angular_impulse
        work += step.work
    s = left.state
    velocity = complex(s.vx, s.vy) * cmath.exp(1j * s.heading)
    assert abs(1500 * (velocity - 12) - impulse) < 1e-6
    assert abs(2610 * s.yaw_rate - angular) < 1e-9
    assert abs(750 * (abs(velocity)**2 - 144) + 1305 * s.yaw_rate**2 - work) < 1e-5


def test_turn_braking_convergence_in_world_frame():
    # Independent world-frame DOP853 solution, no drag, 1 s at 12 m/s initial.
    reference = complex(10.32666882, 1.01206833)
    positions = []
    for h in (0.01, 0.005, 0.0025):
        m = model(max_step=h)
        for _ in range(50):
            m.step(0.02, 0, 0.4, 0.06)
        positions.append(complex(m.state.position_x, m.state.position_y))
    assert abs(positions[-1] - reference) < 1e-8
    ratio = abs(positions[0] - positions[1]) / abs(positions[1] - positions[2])
    assert 14 < ratio < 19


def assert_contact_bounds(contact, inertia=2610):
    f = contact.forces
    for wheel, x, y in ((contact.front, f.front_x, f.front_y),
                        (contact.rear, f.rear_x, f.rear_y)):
        longitudinal = wheel.c * x + wheel.s * y
        assert wheel.lower - 1e-9 <= longitudinal <= wheel.upper + 1e-9
        assert math.hypot(x, y) <= wheel.limit + 1e-9
    assert contact.work <= 1e-10
    if contact.stopped and contact.moving:
        q = contact.initial
        if contact.pivot_offset is None:
            impulse = complex(f.front_x + f.rear_x + f.road_x, f.front_y + f.rear_y) * contact.moving
        else:
            # The force axes rotate during a pivot. Check the integral in
            # initial axes, independently of the mean body components.
            impulse = contact.pivot_impulse * cmath.exp(-1j * q.psi)
            assert f.front_x + f.rear_x + f.road_x == pytest.approx(1500 * contact.pivot_offset * q.r**2 / 3)
        assert impulse.real == pytest.approx(-1500 * q.vx, abs=1e-10)
        assert impulse.imag == pytest.approx(-1500 * q.vy, abs=1e-10)
        torque = 1.2 * f.front_y - 1.45 * f.rear_y
        assert torque * contact.moving == pytest.approx(-inertia * q.r, abs=1e-10)


@pytest.mark.parametrize("speed", [2, 0.03, 1e-12, 1e-20])
def test_stopping_event_within_step(speed):
    m = model(speed)
    for _ in range(30):
        m.step(0.02, 0, 0.5, 0)
        step = m.last_planar_step
        if step.stop_time is not None:
            break
    assert step.stop_time == pytest.approx(speed / 3.92, rel=1e-12, abs=0)
    assert m.state.position_x == pytest.approx(speed**2 / 7.84, rel=1e-12, abs=0)
    assert m.state.vx == m.state.ax == 0
    assert step.impulse_x < 0 and step.work < 0


def turn_to_stop(sign, h):
    m = model(2, mu=0.3, max_step=h)
    work = angular = 0.0
    impulse = 0j
    for _ in range(50):
        m.step(0.02, 0, 0.5, sign * 0.06)
        step = m.last_planar_step
        for contact in step.contacts:
            assert_contact_bounds(contact)
        impulse += complex(step.impulse_x, step.impulse_y)
        angular += step.angular_impulse
        work += step.work
        if step.stop_time is not None:
            break
    assert step.stop_time is not None
    assert abs(work + 3000) < 0.001
    assert abs(impulse + 3000) < 2e-5
    assert abs(angular) < 1e-9
    s = m.state
    assert s.vx == s.vy == s.yaw_rate == 0
    pose = s.position_x, s.position_y, s.heading
    for _ in range(5):
        m.step(0.037, 0.6, 0.5, sign * 0.06)
        assert pose == (s.position_x, s.position_y, s.heading)
        assert m.last_planar_step.work == 0
        assert m.last_planar_step.stop_time is None
    m.step(0.02, 0, 0, 0)
    assert s.vx == 0
    for _ in range(60):
        m.step(0.02, 0.6, 0, sign * 0.06)
    assert s.vx > 1 and sign * s.yaw_rate > 0
    return step.stop_time, *pose


def test_low_grip_convergence_symmetry_and_relaunch():
    coarse, medium, fine = [turn_to_stop(1, h) for h in (0.005, 0.0025, 0.00125)]
    right = turn_to_stop(-1, 0.005)
    assert coarse == pytest.approx((right[0], right[1], -right[2], -right[3]), abs=1e-11)
    assert math.dist(medium, fine) < math.dist(coarse, medium)
    assert abs(medium[0] - fine[0]) < 1e-6
    assert math.dist(medium[1:3], fine[1:3]) < 1e-5


def test_zero_forward_speed_is_not_rest():
    m = model(0)
    m.state.vy, m.state.yaw_rate = 0.5, 0.3
    m.step(0.005, 0, 0.5, 0.06)
    first = m.last_planar_step.contacts[0]
    longitudinal, lateral = first.front.velocity(0, 0.5, 0.3)
    assert longitudinal == pytest.approx(0.86 * math.sin(0.06))
    assert lateral == pytest.approx(0.86 * math.cos(0.06))
    assert not first.stopped and m.state.vy > 0 and m.state.yaw_rate > 0
    work = first.work
    for _ in range(10):
        m.step(0.02, 0, 0.5, 0.06)
        for contact in m.last_planar_step.contacts:
            assert_contact_bounds(contact)
        work += m.last_planar_step.work
        if m.last_planar_step.stop_time is not None:
            break
    assert m.state.position_y > 0.01
    assert m.state.vx == m.state.vy == m.state.yaw_rate == 0
    assert work == pytest.approx(-750 * 0.5**2 - 1305 * 0.3**2, abs=1e-9)


def test_no_grip_cannot_stop_or_launch():
    m = model(1e-12, mu=0)
    m.step(0.1, 0, 1, 0.1)
    assert m.state.vx == 1e-12 and m.last_planar_step.stop_time is None
    m = model(0, mu=0)
    m.step(0.1, 1, 0, 0)
    assert m.state.vx == m.state.position_x == 0


@pytest.mark.parametrize("fraction", [0.5, 1.0])
def test_rolling_contact_transition(fraction):
    car = reference_vehicle()
    h, steer = 0.005, 0.06
    rate = max(car.cornering_stiffness_f * (1 / car.mass + car.cg_to_front**2 / car.yaw_inertia),
               car.cornering_stiffness_r * (1 / car.mass + car.cg_to_rear**2 / car.yaw_inertia))
    boundary = fraction * rate * h / math.cos(steer)
    samples = []
    for sign in (-1, 1):
        m = model(boundary + sign * 1e-12)
        m.step(h, 0, 0.5, steer)
        s = m.state
        samples.append((s.vx, s.vy, s.yaw_rate, s.ax, s.ay))
    assert samples[0] == pytest.approx(samples[1], abs=1e-8)


def near_stop_model():
    car = DynamicsModel(initial_vx=0.01589534783779978, planar=PlanarConfig(mu=1.0625836790908287))
    car.state.vy = 0.016221433645342787
    car.state.yaw_rate = -0.025839920802788185
    return car


def test_near_stop_optimality_and_event():
    # Independent first-order test in wheel frames. The linear minimum
    # over each disk-strip is its support point or a chord endpoint.
    car = near_stop_model()
    controls = (0.005, 0, 0.7496434684848501, 0.6164303763796299)
    car.step(*controls)
    step = car.last_planar_step
    c, = step.contacts
    assert_contact_bounds(c)
    assert not c.stopped
    f = c.forces
    vx = c.initial.vx + step.impulse_x / 1500
    vy = c.initial.vy + step.impulse_y / 1500
    r = c.initial.r + step.angular_impulse / 2610
    from vehicle_dynamics_toolkit.vehicle import calc_resistance

    gap = f.road_x * vx + abs(vx) * calc_resistance(car.vehicle, c.initial.vx)
    for patch, x, y in ((c.front, f.front_x, f.front_y), (c.rear, f.rear_x, f.rear_y)):
        u, v = patch.velocity(vx, vy, r)
        sx = -patch.limit * u / math.hypot(u, v) if u or v else 0
        sx = min(patch.upper, max(patch.lower, sx))
        support = sx * u - abs(v) * math.sqrt(max(0, patch.limit**2 - sx**2))
        gap += vx * x + (vy + patch.offset * r) * y - support
    assert abs(gap * c.duration) < 1e-12
    car.step(*controls)
    # Independent inner and outer 2048-gon linear programs, rounded outward.
    assert 0.0051558310436 <= car.last_planar_step.stop_time <= 0.0051558312271


def test_contact_solver_failure_is_atomic(monkeypatch):
    from vehicle_dynamics_toolkit import planar_contact

    car = near_stop_model()
    before = asdict(car.state)

    def fail(*args):
        raise ArithmeticError("dual failure")

    monkeypatch.setattr(planar_contact, "_dual", fail)
    with pytest.raises(ArithmeticError, match="dual failure"):
        car.step(0.005, 0, 0.7496434684848501, 0.6164303763796299)
    assert asdict(car.state) == before and car.last_planar_step is None


@pytest.mark.parametrize("dt,h", [(0.005, 0.005), (0.005, 0.0001), (0.0001, 0.005)])
def test_oblique_full_disk_stop_independent_of_grid(dt, h):
    # Both friction disks fully available. Equal velocity at the axles
    # gives opposing forces in the static load ratio and zero yaw moment.
    m = model(0.08, mu=0.3, max_step=h)
    s = m.state
    s.vy, s.heading = 0.06, 0.7
    steps = []
    for _ in range(round(0.04 / dt)):
        m.step(dt, 0, 1, 0)
        steps.append(m.last_planar_step)
    step = steps[-1]
    assert steps[0].end.sensor() == pytest.approx((-2.352, -1.764), abs=1e-12)
    assert step.end.sensor() == (0, 0)
    assert next(p.stop_time for p in steps if p.stop_time) == pytest.approx(0.1 / 2.94, abs=1e-13)
    assert math.fsum(p.work for p in steps) == pytest.approx(-7.5, abs=1e-11)
    assert s.heading == pytest.approx(0.7, abs=1e-14)
    initial = complex(0.08, 0.06) * cmath.exp(0.7j)
    assert abs(complex(s.position_x, s.position_y) - initial * (0.05 / 2.94)) < 1e-14
    assert abs(complex(*step.mean_acceleration(steps, 1500)) + initial / 0.04) < 1e-11
    assert step.mean_acceleration(steps, 1500, heading=s.heading) == pytest.approx((-2, -1.5))
    with pytest.raises(ValueError, match="contiguous"):
        step.mean_acceleration(steps[:1] + steps[2:], 1500)


@pytest.mark.parametrize("phase", [0, 0.00013, 0.00049])
def test_stop_jump_and_fixed_sample_window(phase):
    m = model(3.92 * (0.003 + phase))
    steps = []
    for dt in [0.002, 0.002, 0.001]:
        m.step(dt, 0, 0.5, 0)
        steps.append(m.last_planar_step)
    assert steps[0].end.ax == pytest.approx(-3.92)
    assert steps[1].end.ax == 0
    assert steps[1].stop_time == pytest.approx(0.003 + phase)
    assert steps[2].mean_acceleration(steps, 1500)[0] == pytest.approx(-3.92 * (0.003 + phase) / 0.005)


def test_contact_fraction_independent_of_grid():
    for h in (0.005, 0.001, 0.00001):
        m = model(0.4, max_step=h)
        m.step(0.005, 0, 0, 0)
        step = m.last_planar_step
        share = math.fsum(c.duration for c in step.contacts) / step.dt
        car = m.vehicle
        scale = 0.4 / (car.cornering_stiffness_r * (1 / car.mass + 1.45**2 / car.yaw_inertia))
        assert share == pytest.approx(2 - 2 * scale / 0.005)
    with pytest.raises(ValueError, match="contact_time"):
        PlanarConfig(contact_time=0)

def pivot_model(arm, rate, **kwargs):
    m = model(0, mu=0.6, **kwargs)
    m.vehicle.yaw_inertia = 2000
    m.state.vy = -arm * rate
    m.state.yaw_rate = rate
    return m


@pytest.mark.parametrize("arm", [1.2, -1.45])
@pytest.mark.parametrize("rate", [0.6, -0.6])
def test_fixed_axle_world_impulse_and_stop(arm, rate):
    # Moment about the stationary axle eliminates both unknown reactions.
    inertia = 2000 + 1500 * arm**2
    alpha = -math.copysign(0.6 * 1500 * 9.8 * abs(arm) / inertia, rate)
    stop = -rate / alpha
    for h in (0.005, 0.0001):
        m = pivot_model(arm, rate, max_step=h)
        m.state.heading = 0.7
        rot = cmath.exp(0.7j)
        work = 0
        for i in range(60):
            m.step(0.005, 0, 1, 0)
            p = m.last_planar_step
            work += p.work
            if not i:
                assert p.start.sensor(arm) == pytest.approx((0, 0), abs=1e-12)
                turn = rate * p.dt + alpha * p.dt**2 / 2
                dv = -1j * arm * rot * ((rate + alpha * p.dt) * cmath.exp(1j * turn) - rate)
                assert complex(*p.mean_acceleration([p], 1500)) == pytest.approx(dv / p.dt, abs=1e-12)
            for c in p.contacts:
                if c.moving:
                    assert c.pivot_offset == arm
                    assert_contact_bounds(c, inertia=2000)
            if p.stop_time is not None:
                break
        assert p.stop_time == pytest.approx(stop, abs=1e-12)
        assert p.end.sensor() == (0, 0)
        assert work == pytest.approx(-inertia * rate**2 / 2, abs=1e-9)
        end = p.end.state
        assert complex(end.x, end.y) == pytest.approx(arm * rot * (1 - cmath.exp(0.5j * rate * stop)), abs=1e-12)


@pytest.mark.parametrize("arm", [1.2, -1.45])
def test_capture_signed_limits_and_window(arm):
    windows = []
    for eps in (-1e-8, 0, 1e-8):
        m = pivot_model(arm, 0.6)
        m.state.vy += eps
        m.step(0.005, 0, 1, 0)
        p = m.last_planar_step
        if eps:
            limit = 0.6 * 1500 * 9.8 * (2.65 - abs(arm)) / 2.65
            fixed = p.start.front if arm > 0 else p.start.rear
            assert fixed.body_y == pytest.approx(-math.copysign(limit, eps))
            assert p.contacts[0].captured
            assert 0 < p.contacts[0].moving < p.dt
        assert p.contacts[-1].pivot_offset == arm
        assert p.end.sensor(arm) == pytest.approx((0, 0), abs=1e-12)
        windows.append(p.mean_acceleration([p], 1500))
    for window in windows[::2]:
        assert window == pytest.approx(windows[1], abs=1.1e-6)


@pytest.mark.parametrize("arm,share", [(1.2, 0.6), (-1.45, 0.4)])
def test_pivot_band_and_disk_breakaway(arm, share):
    brake = abs(arm) * 0.6**2 / (0.8 * 9.8 * share)
    for factor in (0.999, 1.001):
        m = pivot_model(arm, 0.6)
        m.step(1e-6, 0, brake * factor, 0)
        p = m.last_planar_step
        assert (p.contacts[0].pivot_offset == arm) == (factor > 1)
        assert p.start.ax == pytest.approx(arm * 0.6**2 * min(factor, 1))
    m = pivot_model(arm, 2.2)
    m.step(1e-6, 0, 1, 0)
    p = m.last_planar_step
    assert p.contacts[0].pivot_offset is None
    fixed = p.start.front if arm > 0 else p.start.rear
    assert math.hypot(fixed.body_x, fixed.body_y) == pytest.approx(fixed.limit)
    # Saturated disk support must oppose incipient acceleration.
    ax, ay = p.start.sensor(arm)
    assert fixed.body_x * ay == pytest.approx(fixed.body_y * ax, abs=1e-8)
    assert fixed.body_x * ax + fixed.body_y * ay < 0
    assert p.mean_acceleration([p], 1500) == pytest.approx(p.start.sensor(), abs=1e-10)


def test_steered_pivot_releases_at_lower_strip_boundary():
    alpha = -0.6 * 1500 * 9.8 * 1.2 / 4160
    y = -1800 * alpha - 0.6 * 1500 * 9.8 * 1.2 / 2.65
    lower = (math.sin(0.6) * y - 0.01 * 0.6 * 0.8 * 1500 * 9.8) / math.cos(0.6)
    boundary = math.sqrt(lower / 1800)
    m = pivot_model(1.2, boundary - 0.002 * alpha)
    m.step(0.005, 0, 0.01, -0.6)
    p = m.last_planar_step
    stick, release = p.contacts
    assert stick.duration == pytest.approx(0.002, abs=1e-14)
    assert release.initial.r == pytest.approx(boundary)
    assert release.pivot_offset is None
    assert release.forces.front_x == pytest.approx(lower)
    assert p.end.state.vx > 0
    for c in p.contacts:
        assert_contact_bounds(c)


def test_static_road_split_preserves_net_pivot_wrench():
    m = pivot_model(1.2, 0.6)
    m.vehicle.rolling_coeff = 0.01
    m.step(0.005, 0, 1, 0)
    p = m.last_planar_step
    c = p.contacts[0]
    # Both endpoints of the road interval give admissible axle reactions.
    for road in (-147, 147):
        x = 1500 * 1.2 * 0.6**2 - road
        assert c.front.lower <= x <= c.front.upper
        assert math.hypot(x, p.start.front.body_y) < c.front.limit
        assert x + road == pytest.approx(p.start.fx)
    assert p.start.sensor(1.2) == pytest.approx((0, 0), abs=1e-12)
    assert p.start.moment == pytest.approx(-2000 * 0.6 * 1500 * 9.8 * 1.2 / 4160)


def test_coast_preserves_drivetrain_readout_and_small_positive_drive():
    m = model(20)
    m.step(0.02, 0, 0.35, 0.04)
    first = m.last_planar_step.start
    brake = 0.35 * m.vehicle.mass * 9.8 * 0.8
    assert first.front.requested_x == pytest.approx(-0.6 * brake)
    assert first.rear.requested_x == pytest.approx(-0.4 * brake)
    assert m.state.engine_torque == 0
    assert m.state.gear > 0 and m.state.engine_rpm >= m.vehicle.idle_rpm
    m.step(0.02, 1e-12, 0, 0)
    assert m.last_planar_step.start.front.requested_x > 0
    assert m.last_planar_step.start.rear.requested_x > 0
