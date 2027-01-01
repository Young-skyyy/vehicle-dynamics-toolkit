"""Offline export through the same sample conventions as installed replay."""

import csv
import json
import sys

import numpy as np
import pytest

from lab.export_paired import _export, main
from lab.replay_inputs import Replay
from vehicle_dynamics_toolkit.verification.replay import replay_csv


def test_synthetic_export(tmp_path, monkeypatch):
    out = tmp_path / "sample"
    monkeypatch.setattr(sys, "argv", ["export", "--synthetic", "--output", str(out)])
    main()
    with pytest.raises(FileExistsError):
        main()
    source = out / "synthetic-0.csv"
    rows = list(csv.DictReader(source.read_text().splitlines()))
    assert len(rows) == 251
    assert float(rows[0]["vx"]) == 10
    assert float(rows[-1]["steer"]) == pytest.approx(np.deg2rad(32) / 15.8)
    assert float(rows[-1]["dt"]) == 0
    assert float(rows[0]["dt"]) == pytest.approx(0.02)
    config = json.loads((out / "synthetic-0.json").read_text())
    replay_csv(source, config, out / "score.json")
    result = json.loads((out / "score.json").read_text())
    assert result["points"] == 250
    assert result["samples"][-1]["reference"] == pytest.approx(np.deg2rad(6))


def test_kit_endpoints_and_tail(tmp_path):
    from lab.replay_inputs import Channel

    t = np.arange(756) * 0.02
    data = {
        "t": t,
        "vx": np.full_like(t, 2),
        "vy": t / 10,
        "steer": t * 0,
        "yaw": t * 0,
    }
    data["vx"][250] = 1.99
    data["steer"][500] = 0.7
    channel = Channel(("synthetic",), "test", "test", "test")
    result = _export(
        Replay(data, dict.fromkeys(data, channel), {}), "test", tmp_path, kit=True
    )
    assert result["excluded"] == {0: ["vx < 2 m/s"], 1: ["vx < 2 m/s"]}
    assert result["windows"] == ["test-2"]
    assert result["incomplete_steps"] == 5
    assert json.loads((tmp_path / "test-2.json").read_text())["initial"]["vy"] == 1
    rows = list(csv.DictReader((tmp_path / "test-2.csv").read_text().splitlines()))
    assert float(rows[0]["dt"]) == t[501] - t[500]
    assert float(rows[0]["steer"]) == 0.7
