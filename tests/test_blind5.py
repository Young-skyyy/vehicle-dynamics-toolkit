"""Protocol invariants without downloading logs or requiring Cap'n Proto."""

import json

import numpy as np
import pytest

from lab import blind5 as b
from lab.blind5_fetch import PILOT, selected
from tests.audi_protocol import verify_both


def test_device_split_and_lock(tmp_path):
    verify_both(tmp_path)
    selection = selected(
        {
            "AUDI_Q3_MK2": [PILOT + "/a/3/s", "x/a/1/s", "x/b/0/s"],
            "AUDI_A3_MK3": ["x/c/2/s", "y/d/5/s"],
        }
    )
    assert list(selection.values()) == ["x/a/1/rlog.zst", "y/d/5/rlog.zst"]
    lock = json.loads(b.LOCK.read_bytes())
    assert lock["source"] == b.source_hashes()
    assert b.PILOT_HASH not in lock["logs"].values()
    assert len(set(lock["logs"].values())) == 18
    with pytest.raises(ValueError, match="Protocol or plant changed since freeze"):
        b.check_lock()
    _check_window()


def test_causal_grid_rejects_gap_even_if_latest_is_fresh():
    words, ok = b.sample([(0, 1), (19, 2), (58, 3)], np.array([0, 18, 20, 60]), 35)
    assert words.tolist() == [1, 1, 2, 3]
    assert ok.tolist() == [True, True, True, False]


def test_exact_duration_direction_and_missing_frame():
    _check_window()


def _check_window():
    # 15 history + 250 predictions + initialization
    words = {
        253: 3600 << 32,
        257: (512 << 24) | (127 << 16),
        262: 100 << 16,
        134: 0,
        289: 0,
        173: 8 << 42,
    }
    bus = {k: [(i * b.PERIOD, v) for i in range(266)] for k, v in words.items()}
    counts, records = b.evaluate(bus)
    assert counts["accepted"] == 1 and records[0][0].shape == (250, 4)
    assert np.max(abs(records[0][1])) == 0
    bus[173][20] = (20 * b.PERIOD, 6 << 42)
    assert b.evaluate(bus)[0]["nonforward"] == 1
    bus[134].pop(100)
    assert b.evaluate(bus)[0]["stale_or_invalid"] == 1
    bus[289].pop()
    assert b.evaluate(bus)[0]["candidates"] == 0


def test_published_endpoints_recompose_by_device():
    report = json.loads(b.LOCK.with_name("blind5.json").read_bytes())
    logs = list(report["logs"].values())
    assert report["lock_sha256"] == b.digest(b.LOCK)
    assert sum(v["selection"]["candidates"] for v in logs) == 199
    for log in logs:
        c = log["selection"]
        assert (
            c["accepted"] + c["nonforward"] + c["stale_or_invalid"] == c["candidates"]
        )
    assert sum(v["windows"] for v in logs) == report["pooled"]["windows"] == 187
    for t in ("1", "3", "5"):
        mse = (
            sum(
                v["windows"] * v["endpoints"][t]["vx"]["rmse"] ** 2
                for v in logs
                if v["windows"]
            )
            / 187
        )
        assert mse**0.5 == pytest.approx(report["pooled"]["endpoints"][t]["vx"]["rmse"])
