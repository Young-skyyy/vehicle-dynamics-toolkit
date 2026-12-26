"""No external data needed for longitudinal study checks."""

import json
from dataclasses import replace

import numpy as np
import pytest

from lab import longitudinal as study
from lab.road_test import CALIBRATION, STEPS, TEST_RUNS, Drive


def synthetic():
    rng = np.random.default_rng(5)
    n = 4 * STEPS + 11
    time = np.cumsum(rng.integers(19000, 21000, n))
    pressure = rng.random(n)
    pedal = rng.random(n)
    ax = 2 * pedal[np.maximum(0, np.arange(n) - 10)] - 0.4 - 0.8 * pressure
    speed = 12 + np.r_[0, np.cumsum(ax[:-1] * np.diff(time) * 1e-6)]
    y = np.column_stack((speed, np.zeros(n), ax, np.zeros(n)))
    return Drive(time, y, pedal, pressure, np.zeros(n))


def test_identification_and_open_loop_history():
    d = synthetic()
    fit = study.fit_linear(d)
    assert fit["lag_steps"] == 10
    assert fit["intercept_mps2"] == pytest.approx(-0.4)
    assert fit["pedal_mps2"] == pytest.approx(2)
    assert fit["pressure_mps2_per_bar"] == pytest.approx(0.8)
    pred = study.baselines(d, fit)
    np.testing.assert_allclose(pred["linear"].ravel(), d.observed[1:1001, 0])
    changed = d.observed.copy()
    changed[np.arange(len(changed)) % STEPS != 0] += 100
    for name, value in study.baselines(replace(d, observed=changed), fit).items():
        np.testing.assert_array_equal(value, pred[name])


def test_no_future_input_or_negative_speed():
    d = synthetic()
    fit = study.fit_linear(d)
    y = d.observed.copy()
    y[0, 2] = -100
    p = d.pedal.copy()
    p[1:] = 0
    pred = study.baselines(replace(d, observed=y, pedal=p), fit)
    assert pred["constant_ax"].min() == 0
    np.testing.assert_allclose(pred["linear"][0, :11], d.observed[1:12, 0])
    with pytest.raises(ValueError, match="rank"):
        study.fit_linear(replace(d, pedal=np.zeros_like(p)))


def test_pairing_and_zero_error():
    x = np.arange(7 * STEPS).reshape(7, STEPS) * 0.01
    report = study.paired_interval({"a": {"linear": x, "vdt": -x}}, draws=20)
    assert report["vdt_minus_linear_rmse_p025_p975"] == [0, 0]
    errors = {name: x * 0 for name in ("vdt", "no_loss", "no_delay", "neither")}
    group = study.attribution(errors, np.zeros(7))["below_0.5"]
    assert group["vdt_sse_share"] is None
    assert group["interaction"] == 0


def test_published_transfer_and_weighting():
    report = json.loads(study.REPORT.read_text())
    study.check_original(report)
    rows = report["train_to_test"]
    assert set(rows) == set(study.RECORDS)
    for train, tests in rows.items():
        assert set(tests) == set(study.RECORDS) - {train}
    pooled = report["primary_pooled"]
    assert pooled["windows"] == 332
    groups = report["primary_by_start"].values()
    assert sum(g["windows"] for g in groups) == 332
    assert sum(g["vdt_sse_share"] for g in groups) == pytest.approx(1)
    for name, stats in pooled["models"].items():
        runs = [rows[CALIBRATION][k] for k in TEST_RUNS]
        weighted = sum(r["windows"] * r["models"][name]["rmse"] ** 2 for r in runs)
        assert weighted == pytest.approx(stats["rmse"] ** 2 * 332)
        assert weighted == pytest.approx(
            sum(g["windows"] * g["mse"][name] for g in groups)
        )
