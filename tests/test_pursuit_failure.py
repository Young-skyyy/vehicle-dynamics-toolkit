"""Strict circle entry, finite route end, and failure propagation."""

import math

import numpy as np
import pytest

from vehicle_dynamics_toolkit.control import (
    PurePursuit,
    ReferencePath,
    SteeringLimits,
    s_curve,
    simulate,
)
from vehicle_dynamics_toolkit.planar import PlanarConfig


def test_strict_circle_boundary_and_finite_endpoint():
    path = ReferencePath(np.array([[0, 0], [10, 0]]))
    inside = 4 - 1e-6
    target = path.pursue(2, inside, 0, 2.65, 4).target
    assert target == pytest.approx([2 + math.sqrt(16 - inside**2), 0])
    for distance in (4, 4 + 1e-6):
        with pytest.raises(ValueError, match="required < 4 m"):
            path.pursue(2, distance, 0, 2.65, 4)
    assert path.pursue(6, 0, 0, 2.65, 4).target == pytest.approx([10, 0])
    with pytest.raises(ValueError, match="ends"):
        path.pursue(6 + 1e-6, 0, 0, 2.65, 4)


def test_pp4_loss_after_bend_is_not_a_completed_run():
    reports = []
    holds = []

    def pedal(state):
        holds.append(state.time_s)
        if 110 <= round(state.time_s * 100) < 170:
            return 0.95 * 0.45 * 1.45 / 2.65 / 0.6 / 0.8
        return 0

    with pytest.raises(ValueError, match=r"t=3\.760 s, rear=.*outside the lookahead") as err:
        simulate(
            ReferencePath(s_curve(length=24)),
            PurePursuit(4),
            speed=12,
            duration=6,
            limits=SteeringLimits(),
            planar=PlanarConfig(mu=0.45, front_brake=0, rolling_cg_height=0.55),
            brake=pedal,
            on_braking=reports.append,
        )
    assert "segment 397" in str(err.value)
    assert "distance=4.0016" in str(err.value)
    assert isinstance(err.value.__cause__, ValueError)
    assert len(holds) == 376
    assert reports == []
