"""Consistency of the published evidence, independent of the accuracy verdict."""

import json

import numpy as np
import pytest

from lab.a2d2 import PUBLISHED
from lab.a2d2_source import ARCHIVES
from lab.reference import REPORT
from lab.road_test import CALIBRATION, FIELDS, LIMITS, STEPS, TEST_RUNS


def test_reports_share_inputs_weighting_and_error_budget():
    road = json.loads(PUBLISHED.read_text())
    reference = json.loads(REPORT.read_text())
    assert road["archive_sha256"] == reference["archives"] == ARCHIVES
    assert road["limits"] == LIMITS
    assert road["calibration"] == CALIBRATION and CALIBRATION not in TEST_RUNS
    assert reference["calibration"]["maps"]["published"] == road["pedal_map"]
    assert reference["calibration"]["bootstrap"]["draws"] == 500
    for report in (road, reference):
        serialized = json.dumps(report)
        assert all(
            name not in serialized
            for name in (
                '"time_us"',
                '"pressure_bar"',
                '"steer_rad"',
                '"observed"',
                '"predicted"',
            )
        )
    runs = [road["results"][key] for key in TEST_RUNS]
    pooled = road["results"]["pooled"]
    assert [r["windows"] for r in runs] == [183, 149]
    assert (
        sum(r["windows"] for r in road["by_initial_speed"].values())
        == pooled["windows"]
    )
    assert road["passed"] == all(r["passed"] for r in runs)
    for field in FIELDS:
        total = sum(r["metrics"][field]["rmse"] ** 2 * r["samples"] for r in runs)
        assert pooled["metrics"][field]["rmse"] == pytest.approx(
            np.sqrt(total / pooled["samples"])
        )
    for key in (*TEST_RUNS, "pooled"):
        run = road["results"][key]
        group = (
            reference["pooled"] if key == "pooled" else reference["recordings"][key]
        )["all"]
        assert group["samples"] == run["samples"] == run["windows"] * STEPS
        for field, limits in LIMITS.items():
            score = run["metrics"][field]
            assert score["passed"] == all(
                score[k] <= limit for k, limit in limits.items()
            )
        assert run["passed"] == all(
            score["passed"] for score in run["metrics"].values()
        )
        original = group["speed"]["published"]
        assert original["peak"] == pytest.approx(run["metrics"]["vx"]["max_abs_error"])
        assert original["rmse"] == pytest.approx(run["metrics"]["vx"]["rmse"])
        r = group["residual"]
        assert original["rmse"] ** 2 == pytest.approx(
            r["acceleration_gap"]["rmse"] ** 2
            + r["closure"]["rmse"] ** 2
            + r["twice_cross_mean"]
        )
