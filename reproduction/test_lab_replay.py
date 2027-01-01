"""Reproduce the shipped lab once, then check its experiment and file contracts."""

import csv
import os
from pathlib import Path

import numpy as np
import pytest

from lab.build import experiment, render


@pytest.fixture(scope="module")
def lab(tmp_path_factory):
    destination = os.environ.get("VDT_LAB_OUTPUT")
    folder = Path(destination) if destination else tmp_path_factory.mktemp("lab")
    data = experiment(folder)
    render(data, folder)
    return folder, data


def test_us101(lab):
    folder, data = lab
    roads = data["roads"]
    assert len(roads) == len({r["id"] for r in roads}) == 41
    for road in roads:
        trace = np.asarray(road["trace"])
        assert trace.shape == (101, 7)
        np.testing.assert_allclose(trace[0, [2, 4]], trace[0, [3, 5]])
        np.testing.assert_allclose(trace[0, [2, 4]], road["fitted"][0])
        assert road["collision"] is None
    stats = data["stats"]
    folds = data["validation"]["folds"]
    pooled = data["validation"]["pooled"]
    assert [f["test_n"] for f in folds] == [26, 3, 12]
    assert [f["headway_s"] for f in folds] == [1.3, 1.1, 1.0]
    assert stats["speed"][0] < stats["constant_speed"][0]
    assert stats["gap"][0] < stats["baseline_gap"][0]
    assert stats["gap"][0] == pytest.approx(pooled["default_gap_rmse_m"])
    # Recompute pooled errors from the full-precision export, never rounded display data.
    with (folder / "following.csv").open(encoding="utf8", newline="") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == len(roads) * 101
    errors = []
    for index, road in enumerate(roads):
        samples = rows[index * 101 : (index + 1) * 101]
        assert all(
            row["episode"] == road["id"] and int(row["session"]) == road["session"]
            for row in samples
        )
        np.testing.assert_allclose(
            [[float(r["fitted_mps"]), float(r["fitted_gap_m"])] for r in samples],
            road["fitted"],
            rtol=0,
            atol=5.1e-6,
        )
        for row in samples[1:]:
            gap = float(row["gap_m"])
            errors.append(
                [
                    float(row["idm_gap_m"]) - gap,
                    float(row["fitted_gap_m"]) - gap,
                    float(row["fitted_mps"]) - float(row["measured_mps"]),
                ]
            )
    np.testing.assert_allclose(
        np.sqrt(np.mean(np.square(errors), axis=0)),
        [
            pooled[k]
            for k in (
                "default_gap_rmse_m",
                "fitted_gap_rmse_m",
                "fitted_speed_rmse_mps",
            )
        ],
        rtol=1e-10,
    )
    assert pooled["default_gap_rmse_m"] == pytest.approx(4.906763)
    assert pooled["fitted_gap_rmse_m"] == pytest.approx(4.371401)
    assert pooled["fitted_wins"] == 25
    # The largest session dominates the pooled result. Preserve the counterexamples.
    assert sum(f["fitted_gap_rmse_m"] > f["default_gap_rmse_m"] for f in folds) == 2


def test_bend_errors(lab):
    _, data = lab
    for key, expected in {
        "8-30-4": 0.044263,
        "8-30-8": 0.111553,
        "12-24-4": 0.18460,
    }.items():
        assert data["tracks"][key]["bend_rmse_m"] == pytest.approx(
            expected, abs=1e-5 if key == "12-24-4" else 1e-6
        )
    assert data["constrained"]["12-24-4"]["bend_rmse_m"] == pytest.approx(
        0.24966, abs=1e-5
    )


def test_export(lab):
    folder, data = lab
    assert len(data["tracks"]) == 27
    html = (folder / "index.html").read_text(encoding="utf8")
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
    assert (folder / "capture/can.asc").is_file()
    assert "__CAR__" not in html

    with (folder / "folds.csv").open(encoding="utf8", newline="") as f:
        assert [int(row["test_n"]) for row in csv.DictReader(f)] == [
            fold["test_n"] for fold in data["validation"]["folds"]
        ]
    with (folder / "constrained_samples.csv").open(encoding="utf8", newline="") as f:
        assert any(row["steer_deg"] != row["command_deg"] for row in csv.DictReader(f))
    assert "IDM headway" in html and "CAN audit" in html
