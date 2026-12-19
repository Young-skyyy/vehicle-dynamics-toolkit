import json

import numpy as np
import pytest

from lab.launch_response import Response, fit
from lab.response_study import FROZEN, crossing, timing
from lab.road_test import FIELDS, Drive

MODEL = json.loads(FROZEN.read_text())
S = Response(**MODEL["response"])


def synthetic(n):
    return Drive(
        np.arange(n) * 20000,
        np.zeros((n, len(FIELDS))),
        np.zeros(n),
        np.zeros(n),
        np.zeros(n),
    )


def test_release_reset_and_pedal_step():
    d = synthetic(200)
    d.pressure_bar[:50] = 10
    d.pressure_bar[60] = 2
    d.pedal[100:] = 1
    u = S.inputs(d, np.zeros(200))
    np.testing.assert_allclose(
        u.ready[[50, 55, 60, 61, 71, 81]], [0, 0.25, 0, 0, 0.5, 1]
    )
    np.testing.assert_allclose(u.pedal[[104, 105, 120, 135]], [0, 1 / 31, 16 / 31, 1])
    assert 0 < u.filtered[61] < 10
    assert u.filtered[91] == 0


def test_response_training_excludes_history():
    rng = np.random.default_rng(8)
    d = synthetic(3000)
    d.pedal[:] = rng.uniform(0, 0.6, 3000)
    d.pressure_bar[::100] = 5
    d.observed[:, 0] = rng.uniform(0.1, 20, 3000)
    angle = rng.normal(0, 0.01, 3000)
    train = np.ones(3000, dtype=bool)
    train[500:1500] = False

    def fitted():
        return fit(d, S.inputs(d, angle).design(d, 50), train, S.history, 50)

    old = fitted()
    d.pressure_bar[~train] = 12
    d.observed[~train, 0] = 0
    d.pedal[~train] = 0
    angle[~train] = 0
    np.testing.assert_allclose(fitted(), old, atol=1e-8)


def test_crossings_keep_misses_and_false_starts():
    assert crossing(np.array([0.4, 0.5]), np.array([0.02, 0.04])) == 0.04
    assert crossing(np.array([0.4]), np.array([0.02])) is None
    rows = [
        {"initial": 0, "max": v, "crossings": {"observed": t, "x": x}}
        for v, t, x in [(1, 1, 0.8), (0.6, 2, None), (0.1, None, 0.4)]
    ]
    result = timing(rows, ["x"])["x"]
    assert result == {
        "launches": 2,
        "misses": 1,
        "mae_s": pytest.approx(0.2),
        "early": 1,
        "false_starts": 1,
    }


def test_no_promotion_on_faster_regression():
    from lab.response_study import assess

    reference = {"peak_mps": 1.1, "rmse_mps": 0.3}
    candidate = {"peak_mps": 0.9, "rmse_mps": 0.31}
    report = {
        "launches": [],
        "pooled": {
            "low": {"response": {"peak_mps": 0.95, "rmse_mps": 0.25}},
            "faster": {
                "response": candidate,
                "baseline": reference,
                "previous": reference,
            },
        },
    }
    assess(report)
    assert not report["passed"]
    candidate["rmse_mps"] = 0.3
    assess(report)
    assert report["passed"]
