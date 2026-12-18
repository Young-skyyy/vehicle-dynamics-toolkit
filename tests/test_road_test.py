"""Offline fixtures exercise the A2D2 replay and the published aggregate contract."""

import json
from dataclasses import replace

import numpy as np
import pytest

from lab import a2d2
from lab.a2d2_source import ARCHIVES, UNITS
from lab.road_test import (
    CALIBRATION,
    FIELDS,
    LIMITS,
    STEPS,
    TEST_RUNS,
    Drive,
    PedalMap,
    Replay,
    align,
    calibrate,
    q7_proxy,
    replay,
    summarize,
)
from vehicle_dynamics_toolkit.vehicle import calc_resistance, calc_wheel_force


def signals():
    times = np.arange(0, (2 * STEPS + 1) * 20000, 20000)
    series = {k: np.column_stack((times, np.full(len(times), 0.0))) for k in UNITS}
    series["vehicle_speed"][:, 1] = 36.0
    series["steering_angle_calculated"][:, 1] = 15.8
    series["steering_angle_calculated_sign"][:, 1] = 1
    series["angular_velocity_omega_z"][:, 1] = 90
    return series


def test_alignment_converts_units_and_never_uses_the_next_sample():
    source = signals()
    pressure = source["brake_pressure"]
    pressure[1:, 1] = 40
    source["brake_pressure"] = np.insert(pressure, 1, [[12000, -0.3]], axis=0)
    source["brake_pressure"][2, 0] = 20001
    drive = align(source)
    assert drive.pressure_bar[1] == -0.3
    assert drive.observed[1, :2] == pytest.approx((10, np.pi / 2))
    assert drive.steer_rad[1] == pytest.approx(-np.pi / 180)
    assert PedalMap(1, 0, 1, 0).controls(drive)[1, 1] == 0


@pytest.mark.parametrize(
    "key,pattern", [("vehicle_speed", "contiguous"), ("acceleration_x", "Stale")]
)
def test_clock_gaps_are_not_interpolated(key, pattern):
    source = signals()
    source[key] = np.delete(source[key], 15, axis=0)
    with pytest.raises(ValueError, match=pattern):
        align(source)


def training():
    random = np.random.default_rng(4)
    count = 2 * STEPS + 1
    v = 10.0
    car = q7_proxy()
    full = calc_wheel_force(car, v) / car.mass
    resistance = calc_resistance(car, v) / car.mass
    pedal = random.uniform(0, 0.45, count)
    pressure = random.uniform(0, 12, count)
    ax = (
        0.8 * full * pedal[np.maximum(0, np.arange(count) - 10)]
        - 0.1 * pressure
        - 0.3
        - resistance
    )
    observed = np.column_stack(
        (np.full(count, v), np.zeros(count), ax, np.zeros(count))
    )
    return Drive(np.arange(count) * 20000, observed, pedal, pressure, np.zeros(count))


def test_identifies_known_delay_and_map():
    d = training()
    fit = calibrate(d)
    assert fit.lag_steps == 10
    assert (
        fit.throttle_gain,
        fit.lift_deceleration,
        fit.pressure_gain,
    ) == pytest.approx((0.8, 0.3, 0.1))
    assert fit.controls(d)[5, 0] == pytest.approx(0.8 * d.pedal[0])
    with pytest.raises(ValueError, match="identifiable"):
        calibrate(replace(d, pedal=np.zeros_like(d.pedal)))


def test_no_target_feedback_between_resets():
    drive = training()
    controls = calibrate(drive).controls(drive)
    a = replay(drive, controls)
    tampered = drive.observed.copy()
    tampered[1:STEPS, :] += 10
    b = replay(replace(drive, observed=tampered), controls)
    np.testing.assert_array_equal(a.predicted, b.predicted)
    assert summarize(a)["metrics"] != summarize(b)["metrics"]
    tampered[STEPS, 0] += 1
    c = replay(replace(drive, observed=tampered), controls)
    np.testing.assert_array_equal(a.predicted[0], c.predicted[0])
    assert a.predicted[1, 0, 0] != c.predicted[1, 0, 0]
    assert c.persistence[1, -1, 0] == tampered[STEPS, 0]


def test_all_step_peak_can_fail_even_if_horizon_and_rmse_are_good():
    truth = np.zeros((2, STEPS, len(FIELDS)))
    pred = truth.copy()
    pred[0, 49, 0] = 1
    pred[1, 68, 0] = 4
    report = summarize(Replay(truth, pred, truth))
    assert report["horizons"]["1"]["vx"]["rmse"] == pytest.approx(np.sqrt(0.5))
    assert report["horizons"]["5"]["vx"]["rmse"] == 0
    assert report["metrics"]["vx"]["rmse"] == pytest.approx(np.sqrt(17 / (2 * STEPS)))
    assert not report["passed"]


def test_end_to_end_uses_calibration_once_before_opening_test_drives(
    tmp_path, monkeypatch
):
    calls = []
    fixture = training()

    def load(_path, key, **kw):
        calls.append(key)
        series = signals()
        if key == CALIBRATION:
            series["acceleration_x"][:, 1] = fixture.observed[:, 2]
            series["brake_pressure"][:, 1] = fixture.pressure_bar
            series["accelerator_pedal"][:, 1] = fixture.pedal * 100
        return series

    monkeypatch.setattr(a2d2, "load_recording", load)
    summary = a2d2.experiment(tmp_path, tmp_path)
    assert calls == [CALIBRATION, *TEST_RUNS]
    assert summary["pedal_map"]["lag_steps"] == 10
    assert summary["results"]["pooled"]["samples"] == 4 * STEPS
    assert not summary["passed"]
    for key in TEST_RUNS:
        report = json.loads((tmp_path / key / "report.json").read_text())
        assert report["samples"] == 2 * STEPS
        assert set(report["peak_locations"]) == set(FIELDS)
        assert "__PAYLOAD__" not in (tmp_path / key / "review.html").read_text(
            encoding="utf8"
        )
    assert not (tmp_path / CALIBRATION).exists()
    with pytest.raises(ValueError, match="Changed"):
        a2d2.verify(summary, {**summary, "passed": True})


def test_published_evidence_is_a_weighted_holdout_and_excludes_traces():
    data = json.loads(a2d2.PUBLISHED.read_text())
    assert data["archive_sha256"] == ARCHIVES
    assert data["limits"] == LIMITS
    assert data["calibration"] == CALIBRATION and CALIBRATION not in TEST_RUNS
    runs = [data["results"][k] for k in TEST_RUNS]
    pooled = data["results"]["pooled"]
    assert [r["windows"] for r in runs] == [183, 149]
    assert pooled["samples"] == 83000
    assert sum(r["windows"] for r in data["by_initial_speed"].values()) == 332
    assert not data["passed"]
    for field in FIELDS:
        total = sum(r["metrics"][field]["rmse"] ** 2 * r["samples"] for r in runs)
        assert pooled["metrics"][field]["rmse"] == pytest.approx(
            np.sqrt(total / pooled["samples"])
        )
    assert all(
        name not in json.dumps(data)
        for name in ("time_us", "pressure_bar", "steer_rad", "observed", "predicted")
    )
