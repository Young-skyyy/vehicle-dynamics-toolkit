"""Independent geometry and actuator checks for the paired lane-change study."""

import math

import numpy as np
import pytest

from lab.pursuit import TIME_STEP_S, compare_steering, run, s_curve
from vehicle_dynamics_toolkit.tracking import (
    ReferencePath,
    SteeringActuator,
    SteeringLimits,
    steering_to_target,
)


def test_offset_line_has_closed_form_solution_and_is_rotation_invariant():
    path = ReferencePath(np.array([[0, 0], [10, 0]]))
    command = path.pursue(1, 3, 0, 2.5, 5)
    assert command.lateral_error_m == 3
    assert np.allclose(command.projection, [1, 0])
    assert np.allclose(command.target, [5, 0])
    assert command.steer_rad == pytest.approx(math.atan(-2 * 2.5 * 3 / 25))
    rotated = ReferencePath(np.array([[0, 0], [0, 10]]))
    assert rotated.pursue(-3, 1, math.pi / 2, 2.5, 5).steer_rad == pytest.approx(
        command.steer_rad
    )


def test_first_forward_exit_even_if_route_returns_inside():
    path = ReferencePath(np.array([[0, 0], [1, 0], [1, 5], [0, 1], [15, 1]]))
    command = path.pursue(0, 0, 0, 2.5, math.sqrt(10))
    assert np.allclose(command.target, [1, 3])


@pytest.mark.parametrize(
    "points", [[], [[0, 0]], [[0, 0], [0, 0]], [[0, math.nan], [0, 1]]]
)
def test_invalid_paths(points):
    with pytest.raises(ValueError):
        ReferencePath(np.array(points))


def test_impossible_targets():
    path = ReferencePath(np.array([[0, 0], [10, 0]]))
    with pytest.raises(ValueError, match="ends"):
        path.pursue(8, 0, 0, 2.5, 3)
    with pytest.raises(ValueError, match="Lookahead"):
        path.pursue(0, 0, 0, 2.5, -2)
    with pytest.raises(ValueError, match="coincide"):
        steering_to_target(0, 0, 0, 2.5)


def test_delay_and_step_response_match_analytical_solution():
    actuator = SteeringActuator(0.01, SteeringLimits(0.03, 0.08, 0.5, 2))
    angles = [actuator.step(0.1) for _ in range(25)]
    assert angles[:3] == [0, 0, 0]
    expected = [0.1 * (1 - math.exp(-i * 0.01 / 0.08)) for i in range(1, 23)]
    assert angles[3:] == pytest.approx(expected)


def test_hard_stops_and_rate_bound_hold_through_reversal():
    a = SteeringActuator(0.1, SteeringLimits(0, 0, 0.25, 1))
    angles = [a.step(u) for u in [1] * 4 + [-1] * 6]
    assert angles == pytest.approx(
        [0.1, 0.2, 0.25, 0.25, 0.15, 0.05, -0.05, -0.15, -0.25, -0.25]
    )


def test_actuator_rejects_ambiguous_timing_and_nonfinite_requests():
    with pytest.raises(ValueError, match="whole"):
        SteeringActuator(0.01, SteeringLimits(delay_s=0.015))
    with pytest.raises(ValueError):
        SteeringLimits(max_rate_rad_s=0)
    actuator = SteeringActuator(0.01)
    with pytest.raises(ValueError):
        actuator.step(math.nan)
    assert [actuator.step(0.01) for _ in range(4)] == [0] * 4


def test_matched_runs_recompute_feedback_and_obey_slew_bound():
    path = ReferencePath(s_curve(length=24))
    ideal, limited = compare_steering(path, 4, 12, 24)
    np.testing.assert_allclose(
        [p.sample.time_s for p in ideal], [p.sample.time_s for p in limited]
    )
    assert all(p.sample.front_steer_rad == p.command_rad for p in ideal)
    assert any(
        abs(a.command_rad - b.command_rad) > 0.01 for a, b in zip(ideal, limited)
    )
    limits = SteeringLimits()
    applied = np.array([p.sample.front_steer_rad for p in limited])
    assert np.max(np.abs(applied)) <= limits.max_angle_rad
    assert (
        np.max(np.abs(np.diff(applied))) <= limits.max_rate_rad_s * TIME_STEP_S + 1e-12
    )


def test_tracking_loss_is_explicit_in_harsher_stress_case():
    limits = SteeringLimits(0.06, 0.08, math.radians(12), math.radians(35))
    with pytest.raises(ValueError, match="outside the lookahead"):
        run(ReferencePath(s_curve(length=24)), 4, 12, 8, limits=limits)


@pytest.mark.parametrize("look", [4, 8])
def test_lookahead_distance_and_mirrored_path(look):
    path = ReferencePath(s_curve())
    p = np.array([23.0, 1.0])
    i, q, _ = path.project(p)
    assert math.dist(path.lookahead_target(p, i, q, look), p) == pytest.approx(look)
    a = run(path, look)
    b = run(ReferencePath(s_curve(-3.5)), look)
    np.testing.assert_allclose(
        [x.rear_y_m for x in a], [-x.rear_y_m for x in b], atol=1e-8
    )
