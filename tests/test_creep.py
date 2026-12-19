import json

import numpy as np
import pytest

from lab.creep import BASE, RESPONSE, Coupling, eligible, estimate
from lab.creep_study import FROZEN, gate
from lab.road_test import FIELDS, Drive

MODEL = json.loads(FROZEN.read_text())
SHAPE = Coupling(**MODEL["shape"])


def drive():
    n = 501
    d = Drive(
        np.arange(n) * 20000,
        np.zeros((n, len(FIELDS))),
        np.zeros(n),
        np.zeros(n),
        np.zeros(n),
    )
    d.observed[:, 0] = 1.5
    d.pressure_bar[:] = 3
    return d


def test_retained_torque_domain():
    assert MODEL["base"] == BASE
    assert MODEL["gain"] > 0
    assert 0 < SHAPE.basis(1.5, 3, 0, 3) < 1
    for args in [
        (0, 3, 0, 3),
        (5, 3, 0, 3),
        (8, 3, 0, 3),
        (1, 0, 0, 3),
        (1, 10, 0, 3),
        (1, 3, 0.1, 3),
        (1, 3, 0, 12),
    ]:
        assert SHAPE.basis(*args) == 0


def test_pressure_history_is_causal_and_ignores_speed_targets():
    d = drive()
    d.pressure_bar[:150] = 15

    def inputs():
        return SHAPE.prepare(RESPONSE.inputs(d, np.zeros(len(d.pedal))))

    model = inputs()
    assert model.basis(150, 1.5) == 0
    assert model.basis(260, 1.5) > 0
    d.pressure_bar[261:] = 12
    d.observed[:, 0] = 10
    np.testing.assert_array_equal(inputs().history[:261], model.history[:261])
    coef = np.r_[BASE["coefficients"], MODEL["gain"]]
    for v in (0.0, 5.0, 12.0):
        assert model.request(260, v, coef) == model.base.request(260, v, coef[:-1])


def test_fold_history_and_estimate():
    d = drive()
    train = np.ones(len(d.pedal), bool)
    train[200:250] = False
    mask = eligible(d, train, 99)
    assert mask[179] and not mask[180:349].any() and mask[349]
    x = np.ones(len(mask))
    assert estimate(x, -x, mask) == 0
    with pytest.raises(ValueError, match="excitation"):
        estimate(x * 0, x, mask)


def test_faster_regression_cannot_pass():
    stats = {
        "low": {"coupled": {"peak_mps": 0.99, "rmse_mps": 0.2}},
        "faster": {
            k: {"peak_mps": 1.2, "rmse_mps": 0.3}
            for k in ("coupled", "response", "previous", "baseline")
        },
    }
    assert all(gate(stats).values())
    stats["faster"]["baseline"]["rmse_mps"] = 0.29
    assert not all(gate(stats).values())
