"""Independent pose and event oracles for turning under braking."""

import cmath
import math

import pytest

from vehicle_dynamics_toolkit import simulation
from vehicle_dynamics_toolkit.simulation import DynamicsModel, reference_vehicle
from vehicle_dynamics_toolkit.vehicle import calc_acceleration


def braking_car():
    car = reference_vehicle()
    car.cd = car.rolling_coeff = 0
    return car


@pytest.mark.parametrize("curvature", [-0.08, 0.0, 0.08])
def test_constant_curvature_partial_stop(monkeypatch, curvature):
    # Prescribe curvature to isolate pose quadrature from tire relaxation.
    slip = 1.45 * curvature

    def prescribed(car, speed, vy, yaw, steer, dt):
        return slip * speed, curvature * speed

    monkeypatch.setattr(simulation, "integrate_lateral", prescribed)
    car = braking_car()
    a = -calc_acceleration(car, 1, throttle=0, brake=0.5)
    dt = 1 / 16
    edge = a * dt
    for v in (0.6 * edge, math.nextafter(edge, 0), edge, math.nextafter(edge, 1)):
        model = DynamicsModel(car, v)
        s = model.state
        s.heading, s.vy, s.yaw_rate = 0.27, slip * v, curvature * v
        model.step(dt, 0, 0.5, 0)
        t = min(dt, v / a)
        length = v * t - a * t**2 / 2
        turn = length * curvature
        chord = length if not curvature else 2 * math.sin(turn / 2) / curvature
        exact = chord * complex(1, slip) * cmath.exp(1j * (0.27 + turn / 2))
        assert s.heading == pytest.approx(0.27 + turn, abs=1e-14)
        assert abs(complex(s.position_x, s.position_y) - exact) < 1e-10
        assert s.gear == int(v > edge)


def test_physical_turn_is_continuous_across_stop_and_substep_edges():
    car = braking_car()
    a = -calc_acceleration(car, 1, throttle=0, brake=0.5)
    for boundary in (0.01, 0.1, a / 16):
        poses = []
        for v in (math.nextafter(boundary, 0), boundary, math.nextafter(boundary, 1)):
            model = DynamicsModel(car, v)
            s = model.state
            s.vy, s.yaw_rate = 0.058 * v, 0.04 * v
            model.step(1 / 16, 0, 0.5, 0.1)
            poses.append((s.heading, s.position_x, s.position_y))
        for pose in poses:
            assert pose == pytest.approx(poses[1], abs=1e-14)


def midpoint_reference(n):
    # Solve the two coupled linear tire equations at the moving midpoint.
    # The last evaluation is at positive speed, avoiding division by zero.
    duration = 7.5 / 3.92
    h = duration / n
    yaw = lateral = heading = 0.0
    position = 0j
    inertia = 1500 * 1.2 * 1.45
    cross = 1.2 * 80000 - 1.45 * 70000
    for j in range(n):
        v = 7.5 * (n - j - 0.5) / n
        aa = 1 + h * 150000 / (2 * 1500 * v)
        ab = h * (cross / (1500 * v) + v) / 2
        ba = h * cross / (2 * inertia * v)
        bb = 1 + h * (1.2**2 * 80000 + 1.45**2 * 70000) / (2 * inertia * v)
        det = aa * bb - ab * ba
        u = lateral + h * 80000 * 0.06 / (2 * 1500)
        w = yaw + h * 1.2 * 80000 * 0.06 / (2 * inertia)
        y = (bb * u - ab * w) / det
        r = (aa * w - ba * u) / det
        position += h * complex(v, y) * cmath.exp(1j * (heading + h * r / 2))
        heading += h * r
        lateral, yaw = 2 * y - lateral, 2 * r - yaw
    return heading, position


def test_variable_step_turn_stop_hold_and_restart():
    heading, position = midpoint_reference(8192)
    h2, z2 = midpoint_reference(16384)
    assert abs(heading - h2) < 1e-9 and abs(position - z2) < 1e-8
    for steps in ((0.1,), (0.025, 0.075), (0.075, 0.025), (0.01,)):
        for sign in (-1, 1):
            model = DynamicsModel(braking_car(), 7.5)
            s = model.state
            for i in range(200):
                model.step(steps[i % len(steps)], 0, 0.5, sign * 0.06)
                if not s.vx:
                    break
            assert s.vx == s.vy == s.yaw_rate == 0
            assert abs(s.heading * sign - heading) < 1e-4
            assert abs(complex(s.position_x, sign * s.position_y) - position) < 0.002
            pose = s.heading, s.position_x, s.position_y
            for _ in range(10):
                model.step(0.037, 0, 0.5, sign * 0.06)
            assert pose == (s.heading, s.position_x, s.position_y)
            model.step(0.01, 0.6, 0, 0)
            assert s.heading == pose[0] and s.vx > 0
            delta = complex(s.position_x - pose[1], s.position_y - pose[2])
            assert abs(delta - 0.005 * s.vx * cmath.exp(1j * s.heading)) < 1e-14
