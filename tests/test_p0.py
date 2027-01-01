import numpy as np
import pytest

from lab import p0
from lab.road_test import STEPS, Drive, replay
from tests.audi_protocol import verify_both


def fixture():
    n = STEPS * 2 + 26
    t = np.arange(n) * 20000
    y = np.zeros((n, 4))
    y[:, 0] = 5
    return Drive(t, y, np.linspace(0, 0.5, n), np.zeros(n), np.zeros(n))


def test_frozen_source_and_original_origins(tmp_path):
    verify_both(tmp_path)
    with pytest.raises(ValueError, match="Protocol or plant changed since freeze"):
        p0.check_lock()
    d = fixture()
    ctrl = p0.FROZEN.controls(d)
    starts, e, _ = p0.sliding(d)
    assert starts.tolist() == [0, 50, 100, 150, 200, 250]
    run = replay(d, ctrl)
    np.testing.assert_array_equal(e[::5], run.predicted - run.measured)
    # Cross-boundary pedal history is required even on a shifted origin.
    assert ctrl[50, 0] == pytest.approx(d.pedal[35] * p0.FROZEN.throttle_gain)
    assert e[1, 0, 0] > e[0, 0, 0]


def test_no_gap_bridging_or_missing_history():
    d = fixture()
    d.time_us[100:] += 400000
    d.pedal[0] = np.nan
    starts = p0.valid_origins(d, p0.FROZEN.controls(d), 5)
    assert min(starts) == 16
    assert all(i + 5 < 100 or i - 15 >= 100 for i in starts)
    assert min(np.diff(starts)) >= 5


def test_votes_align_target_not_window_number():
    errors = np.zeros((5, STEPS, 4))
    errors[0, -1, 0] = 4
    errors[1, 199, 0] = 4
    errors[2, 148, 0] = 4
    a = p0.stability(np.arange(5) * 50, errors)["vx"]["anchors"][0]
    assert (a["votes"], a["available"]) == (2, 5)
    assert a["by_lead_s"] == [[5, 4], [4, 4], [3, 0], [2, 0], [1, 0]]
