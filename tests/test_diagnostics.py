import json

import numpy as np
import pytest

from lab import diagnostics as diag
from lab.road_test import FIELDS, LIMITS, STEPS


def residuals(x):
    return {k: x.copy() for k in ("vdt", "no_loss", "no_delay", "neither")}


def test_exact_limits_and_tied_peaks():
    e = np.zeros(STEPS)
    e[0], e[-1] = -3, 3
    s = diag.screen(residuals(e), LIMITS["vx"])
    assert not s["peak_flag"] and not s["review"]
    assert s["signed_peak"] == -3 and s["peak_step"] == 1
    assert s["severity"] == 1 and not s["improves_both"]
    assert not diag.screen(residuals(np.ones(STEPS)), LIMITS["vx"])["review"]


def test_tradeoff_and_joint_effect_do_not_credit_delay():
    errors = residuals(np.full(STEPS, 1.5))
    errors["no_delay"] *= 0.1
    errors["no_delay"][-1] = 4
    errors["no_loss"] *= 0.5
    errors["neither"] *= 0
    s = diag.screen(errors, LIMITS["vx"])
    assert s["review"] and not s["peak_flag"]
    assert s["improves_both"] == ["no_loss"]
    errors["no_delay"][0] = np.nan
    with pytest.raises(ValueError):
        diag.screen(errors, LIMITS["vx"])


def test_clusters_degenerate_and_scale_invariant():
    x = np.array([[1, 0], [1, 0], [1, 3], [1, 3]], dtype=float)
    for data in (x, x * 100):
        np.testing.assert_array_equal(diag.cluster(data), [1, 1, 2, 2])
    np.testing.assert_array_equal(diag.cluster(np.ones((5, 4))), np.ones(5))
    with pytest.raises(ValueError):
        diag.cluster([[np.inf]])


def test_overlap_and_new_peak():
    signals = {}
    for field in FIELDS:
        e = residuals(np.zeros(STEPS))
        if field in ("vx", "ax"):
            e["vdt"][0] = 4
        e["neither"][1] = 4
        signals[field] = diag.screen(e, LIMITS[field])
    result = diag.counts([{"signals": signals, "severity": 2}])
    assert result["any_peak"] == result["any_review"] == 1
    assert result["signals"]["vx"]["new_peaks"]["neither"] == 0
    assert result["signals"]["ay"]["new_peaks"]["neither"] == 1


def test_consistency_with_original_and_longitudinal():
    s = json.loads(diag.REPORT.read_text())
    ref = json.loads(diag.longitudinal.REPORT.read_text())["primary_pooled"]
    assert s["limits"] == LIMITS
    for groups in (s["groups"], s["drives"].values()):
        for key in ("windows", "any_peak", "any_review"):
            assert sum(g[key] for g in groups) == s["all"][key]
    assert s["all"]["windows"] == ref["windows"]
    vx = s["all"]["signals"]["vx"]
    for name, n in {"vdt": vx["peak"], **vx["peak_after"]}.items():
        assert ref["models"][name]["windows_over_peak"] == n
    assert "/*REPORT*/" not in diag.render(s, [])
