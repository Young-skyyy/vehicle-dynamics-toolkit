"""Whole-vehicle budgets and independent constant-radius checks for the optional kernel."""

import cmath
import math

import pytest

from vehicle_dynamics_toolkit.planar import PlanarConfig
from vehicle_dynamics_toolkit.simulation import DynamicsModel, reference_vehicle


def sedan(speed, **config):
    car = reference_vehicle()
    car.cd = car.rolling_coeff = 0
    return DynamicsModel(car, speed, planar=PlanarConfig(**config))


def stop_and_launch(h, phase, micro):
    m = sedan(0 if micro else 12, mu=0.6 if micro else 0.8)
    s = m.state
    s.yaw_rate = 0.24
    if micro:
        # Reach the R15 lower steering strip after 2 ms, then continue to rest.
        m.vehicle.yaw_inertia = 2000
        alpha = -0.6 * 1500 * 9.8 * 1.2 / 4160
        y = -1800 * alpha - 0.6 * 1500 * 9.8 * 1.2 / 2.65
        s.yaw_rate = math.sqrt((y * math.sin(0.6) - 70.56) / (1800 * math.cos(0.6))) - 0.002 * alpha
        s.vy = -1.2 * s.yaw_rate

    def energy():
        return 750 * (s.vx**2 + s.vy**2) + m.vehicle.yaw_inertia * s.yaw_rate**2 / 2

    initial = energy()
    grid = [h] * round(0.02 / h)
    if phase:
        grid = [phase * h, *grid[1:], (1 - phase) * h]
    launch = 25 if micro else 150
    work = length = 0
    stop = None
    windows = []
    for i in range(launch + 50):
        if i % 5 == 0:
            v = complex(s.vx, s.vy) * cmath.exp(1j * s.heading)
            records = []
        command = (0, 0.7, 0.06) if i < launch else (0.4, 0, 0.06)
        if micro and i == 0:
            command = (0, 0.01, -0.6)
        for dt in grid:
            x, y = s.position_x, s.position_y
            m.step(dt, *command)
            p = m.last_planar_step
            records.append(p)
            work += p.work
            assert abs(energy() - initial - work) < max(0.01, initial * 1e-5)
            if stop is None:
                length += math.hypot(s.position_x - x, s.position_y - y)
                if p.stop_time is not None:
                    stop = (p.stop_time, length, s.position_x, s.position_y, s.heading)
        if i == launch - 1:
            assert stop is not None and s.vx == s.vy == s.yaw_rate == 0
        if i % 5 == 4:
            mean = (complex(s.vx, s.vy) * cmath.exp(1j * s.heading) - v) / 0.1
            assert complex(*p.mean_acceleration(records, 1500)) == pytest.approx(mean, abs=1e-8)
            windows.append(mean)
    assert s.vx > 0.5
    return stop, (s.position_x, s.position_y, s.heading), windows


@pytest.mark.parametrize("micro", [False, True])
def test_turn_stop_launch_grid_and_event_phase(micro):
    stop, end, windows = stop_and_launch(0.00125, 0, micro)
    for phase in (0, 0.75):
        coarse, final, samples = stop_and_launch(0.005, phase, micro)
        assert abs(stop[0] - coarse[0]) < 0.002
        assert abs(stop[1] - coarse[1]) < 0.01
        assert math.dist(stop[2:4], coarse[2:4]) < 0.01
        assert abs(stop[4] - coarse[4]) < 0.0005
        assert math.dist(end[:2], final[:2]) < 0.01
        assert abs(end[2] - final[2]) < 0.0005
        assert max(abs(a - b) for a, b in zip(samples, windows, strict=True)) < 0.1


# Steady circle obtained by solving sum Fx=-m*r*vy, sum Fy=m*r*vx,
# Mz=0 and hypot(vx, vy)=90*r. No force or integration calls in that solve.
W, RATE, STEER = -0.5410448720180424, 0.22230352111569593, 0.03186505947528016


def test_constant_radius_world_solution():
    m = sedan(20)
    s = m.state
    s.vy, s.yaw_rate = W, RATE
    for _ in range(50):
        m.step(0.02, 0.1615276813167371, 0, STEER)
    position = complex(20, W) * (cmath.exp(1j * RATE) - 1) / (1j * RATE)
    assert complex(s.position_x, s.position_y) == pytest.approx(position, abs=1e-9)
    assert (s.vx, s.vy, s.yaw_rate, s.heading) == pytest.approx((20, W, RATE, RATE), abs=1e-10)


@pytest.mark.parametrize("mu,brake,expected", [
    (0.8, 0.8, (16.774097957, 1.177065732, 0.182201507, 13.664830814, -0.114541604, 0.154213775)),
    (0.55, 1, (17.675315644, 0.808752314, 0.148491681, 15.362695882, -0.333938760, 0.110679875)),
])
def test_braking_from_circle(mu, brake, expected):
    # One-second world-frame Newton-Euler DOP853 reference, static loads.
    m = sedan(20, mu=mu)
    s = m.state
    s.vy, s.yaw_rate = W, RATE
    for _ in range(50):
        m.step(0.02, 0, brake, STEER)
        e = m.last_planar_step.start
        q = e.state
        total = 1500 * 9.8 * 0.8 * brake
        front = complex(-0.6 * total, 80000 * (STEER - math.atan2(q.vy + 1.2 * q.r, q.vx)))
        rear = complex(-0.4 * total, -70000 * math.atan2(q.vy - 1.45 * q.r, q.vx))
        f = cmath.rect(min(abs(front), mu * 14700 * 1.45 / 2.65), cmath.phase(front) + STEER)
        r = cmath.rect(min(abs(rear), mu * 14700 * 1.2 / 2.65), cmath.phase(rear))
        assert abs(complex(e.front.body_x, e.front.body_y) - f) < 1e-8
        assert abs(complex(e.rear.body_x, e.rear.body_y) - r) < 1e-8
        assert abs(1500 * complex(e.ax, e.ay) - f - r) < 1e-8
        assert abs(2610 * e.derivative.r - (1.2 * f.imag - 1.45 * r.imag)) < 1e-8
    state = (s.position_x, s.position_y, s.heading, s.vx, s.vy, s.yaw_rate)
    assert state == pytest.approx(expected, abs=1e-4)
