import json
from pathlib import Path

import numpy as np
import pytest

from lab.launch import Shape, roll
from lab.launch_study import score
from lab.road_test import FIELDS, STEPS, Drive

MODEL = json.loads((Path(__file__).parents[1] / "lab/data/launch-map.json").read_text())
SHAPE = Shape(**MODEL["shape"])


def synthetic(n):
    return Drive(
        np.arange(n) * 20000,
        np.zeros((n, len(FIELDS))),
        np.zeros(n),
        np.zeros(n),
        np.zeros(n),
    )


def test_brake_release_and_open_loop():
    drive = synthetic(STEPS + 1)
    drive.pressure_bar[:100] = 10
    coef = np.array(MODEL["coefficients"])
    predicted = roll(drive, SHAPE, coef).predicted
    assert np.all(predicted[0, :100, 0] == 0)
    assert predicted[0, 100, 0] > 0
    drive.observed[1:, 0] = 20
    np.testing.assert_array_equal(roll(drive, SHAPE, coef).predicted, predicted)
    coef[0] = 0
    assert np.all(roll(drive, SHAPE, coef).predicted[:, :, 0] == 0)


def test_lag_and_fold_isolation():
    drive = synthetic(2000)
    drive.pedal[30:] = 1
    assert np.flatnonzero(SHAPE.pedal(drive))[0] == 30 + SHAPE.lag
    rng = np.random.default_rng(4)
    drive.pedal[:] = rng.random(2000)
    drive.observed[:, 0] = rng.uniform(1, 21, 2000)
    drive.pressure_bar[:] = rng.uniform(0, 5, 2000)
    train = np.ones(2000, dtype=bool)
    train[600:1200] = False
    original = SHAPE.fit(drive, 50, train)
    drive.observed[~train, 0] = 0
    drive.pedal[~train] = 0
    drive.pressure_bar[~train] = 10
    np.testing.assert_allclose(SHAPE.fit(drive, 50, train), original, atol=1e-10)


def test_no_excitation():
    with pytest.raises(ValueError, match="Insufficient excitation"):
        SHAPE.fit(synthetic(501), 50, np.ones(501, dtype=bool))


def test_peak_and_rmse_are_separate():
    errors = np.zeros((3, STEPS))
    errors[:, 0] = [-1, 1.01, 0]
    errors[2, :] = 0.4
    report = score(errors)
    assert report["windows_meeting_peak"] == 2
    assert report["windows_meeting_both"] == 1
