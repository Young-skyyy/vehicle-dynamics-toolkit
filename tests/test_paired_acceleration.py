"""Independent CG observation examples for the paired Audi replay."""

import math
from types import SimpleNamespace

import pytest

from lab.road_test import q7_proxy
from reproduction.paired_inputs import interval_ay
from vehicle_dynamics_toolkit.planar import Motion, PlanarConfig, advance
from vehicle_dynamics_toolkit.simulation import DriverInput
from vehicle_dynamics_toolkit.vehicle import G


def test_constant_world_velocity_has_zero_acceleration():
    # The lateral component in rotating axes changes even in inertial coasting.
    end = SimpleNamespace(heading=math.pi / 2, vy=-12)
    assert interval_ay(12 + 0j, 0, end, 0.02) == pytest.approx(0, abs=1e-12)


def observe(car, q, command, substep):
    dt = 0.02
    step = advance(car, PlanarConfig(max_step=substep), q, command, 0, dt)
    state = step.end.state
    sample = interval_ay(
        complex(q.vx, q.vy),
        q.psi,
        SimpleNamespace(heading=state.psi, vy=state.vy),
        dt,
    )
    impulse = step.mean_acceleration([step], car.mass, heading=state.psi)[1]
    assert sample == pytest.approx(impulse, abs=1e-12)
    return sample


@pytest.mark.parametrize("yaw", [-0.01, 0.01])
def test_rolling_circle_in_contact_converges_to_analytic_mean(yaw):
    car = q7_proxy()
    car.cd = car.rolling_coeff = 0
    speed = 0.1
    lateral = car.cg_to_rear * yaw
    q = Motion(0, 0, 0.4, speed, lateral, yaw)
    cmd = DriverInput(steer=math.atan(car.wheelbase * yaw / speed))
    angle = 0.02 * yaw
    exact = (speed * math.sin(angle) + lateral * (1 - math.cos(angle))) / 0.02
    coarse = observe(car, q, cmd, 0.005)
    fine = observe(car, q, cmd, 0.0003125)
    assert abs(fine - exact) < abs(coarse - exact) / 12
    assert fine == pytest.approx(exact, rel=0.02)


def test_sustained_sliding_is_not_suppressed():
    car = q7_proxy()
    car.cd = car.rolling_coeff = 0
    # Both axles slide left for the full hold, zero yaw moment at static loads.
    q = Motion(0, 0, 0, 0.1, 0.3, 0)
    assert observe(car, q, DriverInput(), 0.005) == pytest.approx(-G)
