"""Independent straight-line stopping oracles for the fixed-step reference plant."""

import copy
import math
import pickle
from fractions import Fraction

import pytest

from vehicle_dynamics_toolkit.simulation import DynamicsModel, reference_vehicle
from vehicle_dynamics_toolkit.vehicle import calc_acceleration, calc_wheel_force


@pytest.mark.parametrize("dt", [0.1, 0.037, 0.01, 0.001])
def test_constant_deceleration_hold_and_restart(dt):
    car = reference_vehicle()
    car.cd = car.rolling_coeff = 0.0
    v0 = 3.713
    decel = 0.5 * 0.8 * 9.8
    stop = v0 / decel
    model = DynamicsModel(car, initial_vx=v0)
    s = model.state
    for i in range(1, math.ceil(stop / dt) + 1):
        u = s.vx
        model.step(dt, 0, 0.5, 0)
        t = min(i * dt, stop)
        assert s.vx == pytest.approx(v0 - decel * t, abs=1e-12)
        assert s.ax * dt == pytest.approx(s.vx - u, abs=1e-14)
        assert s.position_x == pytest.approx(v0 * t - decel * t**2 / 2, abs=1e-12)
        assert s.vx**2 + 2 * decel * s.position_x == pytest.approx(v0**2, abs=1e-11)
    assert s.vx == 0 and s.t - dt < stop <= s.t
    assert s.t - dt + u / decel == pytest.approx(stop, abs=1e-12)
    x = s.position_x
    for brake in (1, 0.5, 0, 0):
        model.step(dt, 0, brake, 0.1)
        assert s.position_x == x
        assert s.vx == s.vy == s.yaw_rate == s.ax == s.ay == 0
        assert s.position_y == s.heading == s.gear == s.engine_rpm == 0
    model.step(dt, 0.6, 0, 0)
    assert s.vx > 0 and s.gear == 1
    assert s.vx == pytest.approx(s.ax * dt)
    assert s.position_x - x == pytest.approx(s.vx * dt / 2)


def test_coast_to_rest_converges_with_frozen_drag():
    v0 = 10.0
    a = 0.015 * 9.8
    k = 0.5 * 1.225 * 0.30 * 2.2 / 1500
    stop = math.atan(v0 * math.sqrt(k / a)) / math.sqrt(k * a)
    distance = math.log1p(k * v0**2 / a) / (2 * k)
    for dt in (0.1, 0.037, 0.01):
        model = DynamicsModel(initial_vx=v0)
        s = model.state
        work = 0.0
        for i in range(math.ceil(stop / dt) + 1):
            u, x = s.vx, s.position_x
            decel = a + k * u**2
            model.step(dt, 0, 0, 0)
            assert 0 <= s.vx < u and s.position_x > x
            work += 1500 * decel * (s.position_x - x)
            if s.vx == 0:
                break
        assert s.vx == 0
        event = i * dt + u / decel
        assert s.t - dt <= event <= s.t
        assert abs(event - stop) < 0.09 * dt
        assert abs(s.position_x - distance) < 0.56 * dt
        assert work == pytest.approx(750 * v0**2, abs=1e-7)


def test_near_stop_preserves_positive_motion_until_crossing():
    car = reference_vehicle()
    car.cd = car.rolling_coeff = 0.0
    dt = 0.01
    decel = 0.5 * 0.8 * 9.8
    model = DynamicsModel(car, initial_vx=decel * dt + 1e-12)
    s = model.state
    model.step(dt, 0, 0.5, 0)
    assert 0 < s.vx < 2e-12 and s.gear == 1
    u = s.vx
    model.step(dt, 0, 0.5, 0)
    assert s.ax == -u / dt and s.vx == s.gear == 0


@pytest.mark.parametrize("dt, steps", [(1 / 64, 64), (0.001, 1000), (0.01, 100)])
def test_stop_at_grid_and_adjacent_speeds(dt, steps):
    car = reference_vehicle()
    car.cd = car.rolling_coeff = 0.0
    a = -calc_acceleration(car, 1, throttle=0, brake=0.5)
    for v in (3.92, math.nextafter(a, 0), a, math.nextafter(a, math.inf), a + 1e-12):
        model = DynamicsModel(car, v)
        # Sum binary inputs as rationals, independent of integrator rounding.
        expected = max(0.0, float(Fraction(v) - steps * Fraction(a) * Fraction(dt)))
        for _ in range(steps):
            model.step(dt, 0, 0.5, 0)
        s = model.state
        assert s.vx == pytest.approx(expected, rel=1e-12, abs=0)
        assert s.gear == int(expected > 0)
        assert s.engine_rpm == (car.idle_rpm if expected else 0)
        assert s.position_x == pytest.approx((v**2 - expected**2) / (2 * a), abs=1e-13)
        assert calc_wheel_force(car, s.vx, 0) == 0
        force = calc_wheel_force(car, 0, 0.6)
        model.step(dt, 0.6, 0, 0)
        assert s.vx == expected + dt * (force / car.mass)


@pytest.mark.parametrize("brake", [0.1, 0.2, 0.5, 1.0])
def test_drive_brake_work_and_hold(brake):
    model = DynamicsModel(initial_vx=0.01)
    s, car = model.state, model.vehicle
    dt = 1 / 32
    for _ in range(20):
        u, x = s.vx, s.position_x
        drive = calc_wheel_force(car, u, 0.6)
        drag = 0.015 * 1500 * 9.8 + 0.5 * 1.225 * 0.30 * 2.2 * u**2
        net = drive - drag - brake * 1500 * 9.8 * 0.8
        model.step(dt, 0.6, brake, 0)
        work = net * (s.position_x - x)
        assert 750 * (s.vx**2 - u**2) == pytest.approx(work, abs=1e-11)
        if not u and net < 0:
            assert s.vx == s.ax == work == 0
            assert s.gear == 1 and s.engine_torque > 0
    assert (s.vx == 0) == (net < 0)
    model.step(dt, 0.6, 0, 0)
    assert s.vx > 0


def test_default_vehicle_stop_gear_one_ulp_apart():
    # This binary step makes the frozen deceleration impulse exact.
    v = 0.25418858830565355
    for u in (math.nextafter(v, 0), v, math.nextafter(v, 1)):
        model = DynamicsModel(initial_vx=u)
        s = model.step(1 / 16, 0, 0.5, 0)
        assert s["vx"] == max(0, u - v)
        assert s["gear"] == int(u > v)
        assert s["engine_rpm"] == (800 if u > v else 0)


def test_brake_hold_boundary_and_release():
    car = reference_vehicle()
    drive = calc_wheel_force(car, 0, 0.6)
    boundary = (drive - 0.015 * 1500 * 9.8) / (1500 * 9.8 * 0.8)
    for b in (math.nextafter(boundary, 0), math.nextafter(boundary, 1)):
        model = DynamicsModel(car)
        s = model.step(1 / 32, 0.6, b, 0)
        assert (s["vx"] > 0) == (b < boundary)
        assert s["gear"] == 1
        assert model.step(1 / 32, 0.6, 0, 0)["vx"] > s["vx"]


@pytest.mark.parametrize("cut", [1, 32, 63, 64, 65])
def test_full_model_resume_at_stop(cut):
    car = reference_vehicle()
    car.cd = car.rolling_coeff = 0
    a = -calc_acceleration(car, 1, throttle=0, brake=0.5)

    def advance(model, step):
        if step < 65:
            return model.step(1 / 64, 0, 0.5, 0)
        return model.step(1 / 64, 0.6, 0, 0)

    for speed in (a, math.nextafter(a, math.inf), a + 1e-12):
        reference = DynamicsModel(car, speed)
        expected = [advance(reference, i) for i in range(68)]
        assert expected[63]["vx"] == speed - a
        assert expected[64]["vx"] == 0 < expected[65]["vx"]

        model = DynamicsModel(car, speed)
        for i in range(cut):
            advance(model, i)
        # A telemetry dictionary does not include the integrator's low bits.
        copies = (copy.deepcopy(model), pickle.loads(pickle.dumps(model)), model)
        for resumed in copies:
            assert [advance(resumed, i) for i in range(cut, 68)] == expected[cut:]
