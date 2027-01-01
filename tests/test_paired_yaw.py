"""Speed-conditioned replay uses current inputs and endpoint observations."""

import json
import math
from pathlib import Path

import pytest

from vehicle_dynamics_toolkit.cli import main
from vehicle_dynamics_toolkit.simulation import DynamicsModel, PlanarConfig

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


def compare(tmp_path, name, data=None):
    source = EXAMPLES / "paired-yaw.csv"
    if data is not None:
        source = tmp_path / (name + ".csv")
        source.write_text("t,vx,steer,yaw_rate\n" + data, encoding="utf8")
    out = tmp_path / (name + ".json")
    assert (
        main(
            [
                "replay",
                "--controls",
                str(source),
                "--config",
                str(EXAMPLES / "paired-yaw.json"),
                "--output",
                str(out),
            ]
        )
        == 0
    )
    return json.loads(out.read_text(encoding="utf8"))


def test_example_pair(tmp_path):
    result = compare(tmp_path, "pair")
    assert result["points"] == len(result["samples"]) == 250
    assert result["unit"] == "rad/s"
    for name, expected in [("legacy", 0.01838080256), ("planar", 0.01892691373)]:
        errors = [row[name] - row["reference"] for row in result["samples"]]
        scores = result["scores"][name]
        assert scores["rmse"] == pytest.approx(
            math.sqrt(sum(x * x for x in errors) / 250)
        )
        assert scores["rmse"] == pytest.approx(expected, abs=1e-9)
        assert scores["peak_abs"] == max(map(abs, errors))


def test_current_speed_and_steer_only(tmp_path):
    a = compare(tmp_path, "a", "0,15,0,0\n.015,10,.03,0\n.04,19,0,0\n")
    b = compare(tmp_path, "b", "0,15,0,0\n.015,10,.03,7\n.04,12,-.5,8\n")
    assert [r["reference"] for r in b["samples"]] == [7, 8]
    for name, cfg in [("legacy", None), ("planar", PlanarConfig())]:
        model = DynamicsModel(initial_vx=10, planar=cfg)
        model.vehicle.cd = model.vehicle.rolling_coeff = 0
        expected = model.step(0.025, 0, 0, 0.03)["yaw_rate"]
        assert expected > 0
        for result in (a, b):
            assert [row[name] for row in result["samples"]] == pytest.approx(
                [0, expected]
            )


@pytest.mark.parametrize(
    "tail", ["", ".02,12,0,nan", "0,12,0,0", ".2,12,0,0", ".02,12,.9,0", ".02,1,0,0"]
)
def test_pair_rejects_incomplete_or_invalid_samples(tmp_path, tail):
    with pytest.raises(SystemExit):
        compare(tmp_path, "bad", "0,12,0,0\n" + tail)
    assert not (tmp_path / "bad.json").exists()


def test_explicit_holds_match_direct_steps(tmp_path):
    from vehicle_dynamics_toolkit.vehicle import Vehicle
    from vehicle_dynamics_toolkit.verification.replay import replay_csv

    source = tmp_path / "holds.csv"
    out = tmp_path / "scores.json"
    source.write_text(
        "dt,vx,steer,yaw_rate,throttle,brake\n"
        "0.01999999999999999,16,.18,.11,.5,0\n"
        ".021,15,.12,7,0,.85\n"
        "0,0,0,8,0,0\n",
        encoding="utf8",
    )
    config = {
        "plant": "paired-yaw",
        "initial": {"vy": -0.2},
        "vehicle": {
            "name": "Test",
            "mass_kg": 1900,
            "power_kw": 100,
            "drag_coeff": 0.42,
            "rolling_coeff": 0.03,
            "torque_curve": {"0": 200, "5000": 120},
        },
        "planar": {"mu": 0.55},
    }
    replay_csv(source, config, out)
    rows = json.loads(out.read_text())["samples"]
    assert [r["reference"] for r in rows] == [7, 8]
    for name, cfg in [("legacy", None), ("planar", PlanarConfig(mu=0.55))]:
        car = Vehicle(
            "Test", 1900, 100, drag_coeff=0.42, torque_curve={0: 200, 5000: 120}
        )
        car.rolling_coeff = 0.03
        model = DynamicsModel(car, 16, planar=cfg)
        model.state.yaw_rate, model.state.vy = 0.11, -0.2
        model.step(0.01999999999999999, 0.5, 0, 0.18)
        assert rows[0][name] == model.state.yaw_rate
        model.state.vx = 15
        model.step(0.021, 0, 0.85, 0.12)
        assert rows[1][name] == model.state.yaw_rate
        assert rows[1]["t"] == model.state.t
    del config["vehicle"]["rolling_coeff"]
    with pytest.raises(ValueError, match="rolling_coeff"):
        replay_csv(source, config, tmp_path / "missing.json")
