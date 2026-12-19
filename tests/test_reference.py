"""Offline checks for paired identification and the optional CommonRoad adapter."""

import json
from dataclasses import replace

import numpy as np
import pytest

from lab.identification import bootstrap, condition, matched_intervals
from lab.reference import REPORT, commonroad, decompose
from lab.road_test import STEPS, Drive, profile, q7_proxy, replay
from vehicle_dynamics_toolkit.vehicle import G


def drive(n=2 * STEPS + 1):
    rng = np.random.default_rng(23)
    t = np.cumsum(rng.integers(19000, 21001, size=n))
    ax = rng.uniform(-0.2, 0.2, n)
    v = 6 + np.r_[0, np.cumsum(ax[:-1] * np.diff(t) * 1e-6)]
    y = np.column_stack((v, np.zeros(n), ax, np.zeros(n)))
    return Drive(t, y, rng.random(n), rng.random(n) * 3, np.full(n, 0.1))


def test_matching_uses_elapsed_time_and_excludes_stops():
    d = drive()
    d.observed[70, 0] = 0
    starts, _, targets = matched_intervals(d)
    assert starts[0] == 120
    np.testing.assert_allclose(targets["imu"], targets["speed"], atol=1e-12)


def test_lag_recovery_and_structural_confounding():
    _, X, _ = matched_intervals(drive(4001))
    x = X[10]
    y = x @ [0.8, 0.4, 0.1]
    m, loss = profile(X, y)
    assert m.lag_steps == 10 and loss["10"] < 1e-12
    assert condition(x)["rank"] == 3
    augmented = np.column_stack((x, G * x[:, 1]))
    assert condition(augmented)["rank"] == 3
    np.testing.assert_allclose(augmented @ [0.8, 0.4 - G * 0.01, 0.1, 0.01], y)
    with pytest.raises(ValueError, match="identifiable"):
        profile({10: augmented}, y)


def test_paired_bootstrap_has_no_artificial_difference():
    starts, X, _ = matched_intervals(drive(4100))
    y = X[5] @ [0.7, 0.3, 0.1]
    stats = bootstrap(starts, X, {"imu": y, "speed": y}, draws=20)
    assert stats["accepted"] == 20
    assert stats["delay_counts"]["imu"]["5"] == 20
    assert not np.any(list(stats["speed_minus_imu"].values()))


def test_velocity_identity_resets_at_window_boundary():
    d = drive()
    controls = np.column_stack((d.pedal, np.zeros(len(d.time_us)), d.steer_rad))
    run = replay(d, controls)
    gap, closure = decompose(d, run)
    np.testing.assert_allclose(closure, 0, atol=1e-12)
    np.testing.assert_allclose(
        gap, run.predicted[:, :, 0] - run.measured[:, :, 0], atol=1e-12
    )


def test_commonroad_open_loop_and_conditional_boundary():
    pytest.importorskip("vehiclemodels.vehicle_dynamics_ks")
    d = drive()
    controls = np.column_stack((d.pedal, np.zeros(len(d.time_us)), d.steer_rad))
    ks = commonroad(d, controls)
    np.testing.assert_allclose(
        ks[:, :, 0], replay(d, controls).predicted[:, :, 0], atol=1e-12
    )
    np.testing.assert_allclose(
        ks[:, :, 1], ks[:, :, 0] * np.tan(0.1) / q7_proxy().wheelbase
    )
    obs = d.observed.copy()
    obs[1:STEPS, 0] += 4
    changed = replace(d, observed=obs)
    np.testing.assert_array_equal(commonroad(changed, controls), ks)
    assert commonroad(changed, controls, measured_speed=True)[0, 0, 1] != ks[0, 0, 1]


def test_report_keeps_failed_peak_and_cross_term():
    data = json.loads(REPORT.read_text())
    assert data["calibration"]["bootstrap"]["draws"] == 500
    g = data["pooled"]["all"]
    assert g["samples"] == 83000
    assert g["speed"]["published"]["peak"] > 3
    residual = g["residual"]
    assert g["speed"]["published"]["rmse"] ** 2 == pytest.approx(
        residual["acceleration_gap"]["rmse"] ** 2
        + residual["closure"]["rmse"] ** 2
        + residual["twice_cross_mean"]
    )
