"""Regression and leakage checks for IDM replay and its session-level evaluation."""

import json

import numpy as np
import pytest

from lab.follow import SESSION_ORIGINS_MS, cross_validate
from vehicle_dynamics_toolkit import following, vehicle


@pytest.fixture(scope="module")
def episodes():
    # Unequal session sizes expose accidental averaging of fold averages.
    t = np.arange(101) / 10
    cases = []
    for session, origin in enumerate(SESSION_ORIGINS_MS, 1):
        for i in range(session):
            leader = 10 + session + np.sin(t)
            ego = np.full_like(t, 10 + i)
            gap = 20 + (session - i) * t
            trace = np.column_stack((t, leader, ego, ego, gap, gap, gap))
            cases.append((f"{origin}-{i}-9", trace, None))
    return cases


@pytest.fixture(scope="module")
def report(episodes):
    return cross_validate(episodes)


def test_default_is_preserved_and_headway_reaches_controller():
    for name in ("idm_acceleration", "acc_simulation", "car_following_simulation"):
        assert getattr(vehicle, name) is getattr(following, name)
    profile = [(0, 36), (2, 36)]
    initial = (profile, 36, 20)
    default = vehicle.acc_simulation(*initial)
    assert default == following.acc_simulation(*initial, headway_s=1.5)
    short = following.acc_simulation(*initial, headway_s=1.0)
    assert short["gap_m"][-1] < default["gap_m"][-1]
    assert (
        short["gap_m"]
        == following.car_following_simulation(36, 36, 20, 2, headway_s=1.0)["gap_m"]
    )
    for bad in [float("inf"), float("nan"), -1.0]:
        with pytest.raises(ValueError):
            following.acc_simulation(*initial, headway_s=bad)


def test_cross_validation_uses_every_episode_once(episodes, report):
    json.dumps(report, allow_nan=False)
    assert set(report["predictions"]) == {key for key, _, _ in episodes}
    folds = report["folds"]
    assert sum(f["test_n"] for f in folds) == len(episodes)
    for fold in folds:
        assert fold["train_n"] + fold["test_n"] == len(episodes)
        assert fold["n"] == list(report["episode_session"].values()).count(
            fold["session"]
        )
    pooled = report["pooled"]
    errors = []
    for key, trace, _ in episodes:
        prediction = np.asarray(report["predictions"][key])
        assert prediction.shape == (101, 2)
        np.testing.assert_allclose(prediction[0], trace[0, [2, 4]])
        errors.extend(prediction[1:] - trace[1:, [2, 4]])
    np.testing.assert_allclose(
        np.sqrt(np.mean(np.square(errors), axis=0)),
        [pooled["fitted_speed_rmse_mps"], pooled["fitted_gap_rmse_m"]],
    )


def test_held_out_truth_cannot_affect_fit_or_predictions(episodes, report):
    changed = []
    for key, trace, collision in episodes:
        copy = trace.copy()
        if report["episode_session"][key] == 1:
            copy[1:, [2, 4]] += 100.0
        changed.append((key, copy, collision))
    rerun = cross_validate(reversed(changed))
    original, perturbed = report["folds"][0], rerun["folds"][0]
    assert original["headway_s"] == perturbed["headway_s"]
    assert original["train_gap_rmse_m"] == perturbed["train_gap_rmse_m"]
    assert perturbed["fitted_gap_rmse_m"] > 80
    for key, session in report["episode_session"].items():
        if session == 1:
            assert report["predictions"][key] == rerun["predictions"][key]


def test_session_integrity(episodes):
    with pytest.raises(ValueError, match="Duplicate"):
        cross_validate(episodes + [episodes[0]])
    with pytest.raises(ValueError, match="three recording"):
        cross_validate(episodes[:1])
    bad_key = f"{SESSION_ORIGINS_MS[0] + 15_100}-1-2"
    with pytest.raises(ValueError, match="recording"):
        cross_validate([(bad_key, *episodes[0][1:])])
