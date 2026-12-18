import csv
import math

import numpy as np
import pytest

from lab.build import experiment, render
from lab.follow import aggregate, replay
from lab.pursuit import ReferencePath, metrics, run, s_curve


def test_replay():
    cases = list(replay())
    assert len(cases) == len({case[0] for case in cases}) == 41
    for _, a, collision in cases:
        assert a.shape == (101, 7)
        assert a[0, 2] == pytest.approx(a[0, 3])
        assert a[0, 4] == pytest.approx(a[0, 5])
        assert collision is None
    results = aggregate(cases)
    assert results["gap"][0] == pytest.approx(4.90676, abs=0.0001)
    assert results["speed"][0] < results["constant_speed"][0]
    assert results["gap"][0] < results["baseline_gap"][0]
    assert results["gap"][0] == pytest.approx(
        np.sqrt(np.mean([(r[1][1:, 5] - r[1][1:, 4]) ** 2 for r in cases]))
    )


@pytest.mark.parametrize("look,expected", [(4, 0.044263), (8, 0.111553)])
def test_geometry(look, expected):
    path = ReferencePath(s_curve())
    p = np.array([23.0, 1.0])
    i, q, _ = path.project(p)
    assert math.dist(path.lookahead_target(p, i, q, look), p) == pytest.approx(look)
    a = run(path, look)
    b = run(ReferencePath(s_curve(-3.5)), look)
    assert metrics(a)["bend_rmse_m"] == pytest.approx(expected, abs=1e-6)
    assert np.allclose([x.rear_y_m for x in a], [-x.rear_y_m for x in b])


def test_export(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    data = experiment()
    assert len(data["tracks"]) == 27
    render(data)
    html = (tmp_path / "build/lab/index.html").read_text(encoding="utf8")
    assert "__DATA__" not in html and "8-30-4" in html

    assert "data:image/png;base64,iVBOR" in html
    assert "__studio." not in html
    for case in data["tracks"].values():
        trace = np.array(case["trace"])
        assert np.allclose(np.diff(trace[:, 0]), 0.01)
        assert np.allclose(
            np.hypot(trace[:, 6] - trace[:, 1], trace[:, 7] - trace[:, 2]),
            case["lookahead_m"],
            atol=0.00002,
        )

    assert data["schema_version"] == 2
    assert data["tracks"].keys() == data["constrained"].keys()
    for key, limited in data["constrained"].items():
        assert len(limited["trace"]) == len(data["tracks"][key]["trace"])
        assert all(len(row) == len(data["columns"]["lane"]) for row in limited["trace"])
    assert data["validation"]["pooled"]["n"] == len(data["roads"])
    assert all(len(r["fitted"]) == len(r["trace"]) for r in data["roads"])
    assert data["inspection"]["audit"]["passed"]
    for name, case in data["inspection"]["cases"].items():
        assert case["audit"]["passed"] == (name == "original")
    assert (tmp_path / "build/lab/capture/can.asc").is_file()
    assert "__CAR__" not in html
    folder = tmp_path / "build/lab"
    with (folder / "following.csv").open(encoding="utf8", newline="") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 41 * 101
    for index, road in enumerate(data["roads"]):
        sample = rows[index * 101 + 100]
        assert sample["episode"] == road["id"]
        assert int(sample["session"]) == road["session"]
        assert float(sample["fitted_gap_m"]) == pytest.approx(
            road["fitted"][-1][1], abs=0.0000051
        )
    with (folder / "folds.csv").open(encoding="utf8", newline="") as f:
        assert [int(row["test_n"]) for row in csv.DictReader(f)] == [26, 3, 12]
    with (folder / "constrained_samples.csv").open(encoding="utf8", newline="") as f:
        assert any(row["steer_deg"] != row["command_deg"] for row in csv.DictReader(f))
    assert "IDM headway" in html and "CAN audit" in html
