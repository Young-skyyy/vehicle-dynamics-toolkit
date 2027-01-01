"""Synthetic command replay through the real command-line entry point."""

import csv
import json
import math

import pytest

from vehicle_dynamics_toolkit.cli import main
from vehicle_dynamics_toolkit.planar import PlanarConfig
from vehicle_dynamics_toolkit.simulation import DynamicsModel
from vehicle_dynamics_toolkit.verification.replay import replay_csv


@pytest.mark.parametrize("plant,height,vx,y", [
    ("legacy", 0, 11.942154376, 1.182848983),
    ("planar", 0, 15.128758037, 0.800700763),
    ("planar", 0.55, 15.702524812, 1.036399144),
])
def test_circle_replay(tmp_path, plant, height, vx, y):
    initial = {"vx": 20, "vy": -0.5410448720180424, "yaw_rate": 0.22230352111569593}
    config = {"plant": plant, "initial": initial}
    if plant == "planar":
        config["planar"] = {"mu": 0.55, "rolling_cg_height": height}
    settings = tmp_path / "config.json"
    settings.write_text(json.dumps(config))
    controls = tmp_path / "hold.csv"
    controls.write_text("t,throttle,brake,steer\n" + "".join(
        f"{i / 50},0,1,0.03186505947528016\n" for i in range(1, 51)))
    output = tmp_path / "actual.csv"
    assert main(["replay", "--controls", str(controls), "--config", str(settings), "--output", str(output)]) == 0
    with output.open() as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 50
    assert float(rows[-1]["vx"]) == pytest.approx(vx, abs=1e-6)
    assert float(rows[-1]["position_y"]) == pytest.approx(y, abs=1e-6)
    for i, row in enumerate(rows, 1):
        assert row["plant"] == plant
        assert float(row["t"]) == pytest.approx(i / 50)
        if plant == "planar":
            x = float(row["front_x"]) + float(row["rear_x"])
            assert x - float(row["resistance"]) == pytest.approx(1500 * float(row["ax"]))
            assert 2.65 * float(row["front_normal"]) + height * x == pytest.approx(14700 * 1.45)
            moment = 1.2 * float(row["front_y"]) - 1.45 * float(row["rear_y"])
            assert float(row["moment"]) == pytest.approx(moment)


def test_no_implicit_plant_or_command_clipping(tmp_path):
    path = tmp_path / "commands.csv"
    output = tmp_path / "result.csv"
    path.write_text("t,throttle,brake,steer\n0.02,0,1.1,0\n")
    initial = {"vx": 12, "vy": 0, "yaw_rate": 0}
    with pytest.raises(ValueError, match="legacy"):
        replay_csv(path, {"initial": initial}, output)
    with pytest.raises(ValueError, match="invalid command"):
        replay_csv(path, {"initial": initial, "plant": "planar"}, output)
    assert not output.exists()


@pytest.mark.parametrize("sign", [1, -1])
def test_contact_pitch_and_circle_on_braking_and_launch(sign):
    cfg = PlanarConfig(rolling_cg_height=0.55, mu=0.6)
    model = DynamicsModel(initial_vx=0.8, planar=cfg)
    model.state.vy, model.state.yaw_rate = 0.02 * sign, 0.04 * sign
    for i in range(70):
        model.step(0.02, 0 if i < 25 else 0.75, 0.8 if i < 25 else 0, sign * 0.12)
        if i == 24:
            assert model.state.vx == model.state.vy == model.state.yaw_rate == 0
        for c in model.last_planar_step.contacts:
            z = c.forces
            normal = (14700 * 1.45 - 0.55 * (z.front_x + z.rear_x)) / 2.65
            assert c.front.limit == pytest.approx(0.6 * normal, abs=1e-7)
            assert c.rear.limit == pytest.approx(0.6 * (14700 - normal), abs=1e-7)
            assert math.hypot(z.front_x, z.front_y) <= c.front.limit + 1e-7
            assert math.hypot(z.rear_x, z.rear_y) <= c.rear.limit + 1e-7
    assert model.state.vx > 0.5


@pytest.mark.parametrize("steer", [-0.3, 0.3])
def test_pure_rolling_has_no_lateral_tire_request(steer):
    # Both axle velocities point along their wheel planes. The instantaneous
    # geometric state does not require a steady circular trajectory.
    m = DynamicsModel(initial_vx=10, planar=PlanarConfig())
    car = m.vehicle
    car.cornering_stiffness_f = 234008
    r = 10 * math.tan(steer) / car.wheelbase
    m.state.yaw_rate = r
    m.state.vy = car.cg_to_rear * r
    m.step(0.001, 0, 0, steer)
    start = m.last_planar_step.start
    for axle in (start.front, start.rear):
        assert abs(axle.slip) < 1e-14
        assert abs(axle.requested_y) < 1e-9
        assert abs(axle.fy) < 1e-9
    assert abs(start.moment) < 1e-9
    # Substituting the linearized body slope here introduces a false force.
    assert abs(car.cornering_stiffness_f * (math.tan(steer) - steer)) == pytest.approx(2184.757099)
