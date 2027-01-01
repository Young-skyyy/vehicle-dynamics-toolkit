"""Regression checks for the stop oracle and the public restart boundary."""

import importlib.util
import math
from fractions import Fraction
from pathlib import Path

import pytest

from vehicle_dynamics_toolkit.simulation import DynamicsModel, reference_vehicle
from vehicle_dynamics_toolkit.vehicle import calc_acceleration

spec = importlib.util.spec_from_file_location(
    "stop_check", Path(__file__).parents[1] / "scripts/check_stop_boundaries.py"
)
stop_check = importlib.util.module_from_spec(spec)
spec.loader.exec_module(stop_check)


def test_stop_grid_includes_exact_and_adjacent_residuals():
    rows = list(stop_check.cases())
    assert len(rows) == len({row[0] for row in rows}) == 1800
    for i in range(0, len(rows), 3):
        left, center, right = rows[i:i + 3]
        assert left[3] == math.nextafter(center[3], 0)
        assert right[3] == math.nextafter(center[3], math.inf)
        dt, brake = center[2], center[5]
        assert stop_check.expected(dt, left[3], brake) == (0, 0, 0)
        assert stop_check.expected(dt, right[3], brake)[0] > 0


def test_comparator_rejects_false_motion_and_missing_samples():
    row = next(iter(stop_check.cases()))
    record = {"case": row[0], "step": 1, "vx": "1e-18", "gear": 1, "engine_rpm": 800}

    class StoppedPlant:
        def initialize(self, speed):
            self.speed = speed

        def step(self, dt, command):
            return {"vx": 0, "gear": 0, "engine_rpm": 0}

    report = stop_check.check([row], [record], StoppedPlant())
    assert not report["passed"]
    assert report["failed_cases"] == {"cpp": 1, "python": 0, "fmi": 0}
    with pytest.raises(ValueError):
        stop_check.check([row], [], StoppedPlant())


def test_public_speed_starts_a_new_integration():
    car = reference_vehicle()
    car.cd = car.rolling_coeff = 0
    dt = 1 / 64
    a = -calc_acceleration(car, 1, throttle=0, brake=0.5)
    continuous = DynamicsModel(car, a)
    sample = continuous.step(dt, 0, 0.5, 0)
    restarted = DynamicsModel(car, sample["vx"])
    assert restarted.state.t == restarted.state.position_x == 0
    # Each run has its own initial conditions. Never require the two runs to diverge.
    for _ in range(63):
        continuous.step(dt, 0, 0.5, 0)
        restarted.step(dt, 0, 0.5, 0)
    assert continuous.state.vx == continuous.state.gear == 0
    residual = Fraction(sample["vx"]) - 63 * Fraction(dt) * Fraction(a)
    assert restarted.state.vx == max(0, float(residual))
    assert restarted.state.gear == int(residual > 0)
