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
