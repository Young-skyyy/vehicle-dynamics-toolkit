"""Independent force, work and speed checks at ordinary road speeds."""

import csv
import math

import pytest

from vehicle_dynamics_toolkit.planar import Motion, PlanarConfig, WheelForces, evaluate
from vehicle_dynamics_toolkit.simulation import (
    DriverInput,
    DynamicsModel,
    reference_vehicle,
)
from vehicle_dynamics_toolkit.verification.replay import replay, replay_csv


@pytest.mark.parametrize("cfg", [None, PlanarConfig()])
@pytest.mark.parametrize("speed", [10, 20, 30])
@pytest.mark.parametrize("gas, brake", [(0, 0), (0.6, 0), (0, 0.25), (0.5, 0.15)])
def test_known_wheel_forces_and_pedals(cfg, speed, gas, brake):
    car = reference_vehicle()
    car.cd = 0
    car.rolling_coeff = 0.01
    car.gear_ratios = [1.0]
    car.final_drive = 4
    car.trans_efficiency = 0.9
    car.wheel_radius = 0.3
    car.torque_curve = {800: 200, 6200: 200}
    drive = gas * 200 * 4 * 0.9 / 0.3
    braking = brake * 1500 * 9.8 * 0.8
    wheel = WheelForces(0.5 * drive - 0.6 * braking, 0.5 * drive - 0.4 * braking)
    acceleration = (drive - braking - 147) / 1500
    for cmd in [DriverInput(gas, brake), wheel]:
        model = DynamicsModel(car, speed, planar=cfg)
        records = list(replay(model, ((i / 50, cmd) for i in range(1, 51))))
        end = records[-1]
        assert end["vx"] == pytest.approx(speed + acceleration, abs=1e-10)
        assert end["position_x"] == pytest.approx(speed + acceleration / 2, abs=1e-10)
        assert end["ax"] == pytest.approx(acceleration, abs=1e-10)
        if cmd is wheel:
            assert end["gear"] is end["engine_rpm"] is end["engine_torque"] is None
        if cfg:
            assert sum(r["impulse_x"] for r in records) == pytest.approx(
                1500 * acceleration, abs=1e-8
            )
            assert sum(r["work"] for r in records) == pytest.approx(
                1500 * acceleration * (speed + acceleration / 2), abs=1e-7
            )


def test_known_speed_dependent_resistance():
    car = reference_vehicle()
    car.rolling_coeff = 0
    car.area = 2
    car.cd = 0.4
    k = 0.5 * 1.225 * 0.4 * 2 / 1500
    model = DynamicsModel(car, 30, planar=PlanarConfig())
    result = list(replay(model, ((i / 50, WheelForces(0, 0)) for i in range(1, 251))))[
        -1
    ]
    assert result["vx"] == pytest.approx(30 / (1 + 150 * k), abs=1e-10)
    assert result["position_x"] == pytest.approx(math.log1p(150 * k) / k, abs=1e-9)
    assert result["ax"] == pytest.approx(-k * result["vx"] ** 2, abs=1e-10)


@pytest.mark.parametrize("sign", [-1, 1])
def test_measured_longitudinal_force_has_priority(sign):
    car = reference_vehicle()
    angle = 0.2 * sign
    force = -3500
    limit = 0.55 * 1500 * 9.8 * 1.45 / 2.65
    lateral = sign * math.sqrt(limit**2 - force**2)
    q = Motion(0, 0, 0, 20, 0, 0)
    e = evaluate(car, PlanarConfig(mu=0.55), q, WheelForces(force, -1000, angle))
    assert e.front.fx == force
    assert e.front.fy == pytest.approx(lateral)
    assert e.moment == pytest.approx(
        1.2 * (force * math.sin(angle) + lateral * math.cos(angle))
    )
    assert e.fx + e.resistance == pytest.approx(
        force * math.cos(angle) - lateral * math.sin(angle) - 1000
    )


@pytest.mark.parametrize(
    "cfg,v,cmd",
    [
        (None, 20, WheelForces(0, 0, 0.1)),
        (None, 0.01, WheelForces(-2000, -2000)),
        (PlanarConfig(), 0.05, WheelForces(100, 0)),
        (PlanarConfig(mu=0.2), 20, WheelForces(2000, 0)),
        (PlanarConfig(rolling_cg_height=0.5), 20, WheelForces(0, -6500)),
    ],
)
def test_unsupported_force_hold_is_atomic(cfg, v, cmd):
    model = DynamicsModel(initial_vx=v, planar=cfg)
    before = vars(model.state).copy()
    with pytest.raises(ValueError):
        model.step_input(0.02, cmd)
    assert before == vars(model.state)
    assert model.last_planar_step is None


def test_same_csv_entry_and_interval_time(tmp_path):
    cfg = {"plant": "planar", "initial": {"vx": 20, "vy": 0, "yaw_rate": 0}}
    source = tmp_path / "command.csv"
    dest = tmp_path / "result.csv"
    source.write_text(
        "t,front_fx_n,rear_fx_n,steer\n0.015,1000,500,0\n0.04,-600,-400,0\n"
    )
    replay_csv(source, cfg, dest)
    with dest.open() as stream:
        a, b = csv.DictReader(stream)
    assert float(a["front_x"]) == 1000
    assert float(b["rear_x"]) == -400
    assert float(b["t"]) == 0.04
    assert a["engine_torque"] == ""
    assert float(a["vx"]) > 20 > float(b["vx"])
    source.write_text("t,front_fx_n,rear_fx_n,steer,throttle\n0.02,50,50,0,0\n")
    with pytest.raises(ValueError, match="without pedal"):
        replay_csv(source, cfg, tmp_path / "bad.csv")
    with pytest.raises(ValueError, match="finite"):
        WheelForces(float("nan"), 0)


@pytest.mark.parametrize("cfg", [None, PlanarConfig()])
def test_pedal_lag_pressure_and_road_load_are_distinct(cfg):
    import numpy as np

    from lab.road_test import Drive, PedalMap

    car = reference_vehicle()
    car.cd = 0
    car.rolling_coeff = 0.01
    car.gear_ratios = [1.0]
    car.final_drive = 4
    car.trans_efficiency = 0.9
    car.wheel_radius = 0.3
    car.torque_curve = {800: 200, 6200: 200}
    drive = Drive(
        np.array([0, 15000, 40000, 60000]),
        np.zeros((4, 4)),
        np.array([0, 1, 0, 0]),
        np.array([0, 0, 2, 0]),
        np.zeros(4),
    )
    controls = PedalMap(0.5, 0.2, 0.1, 1).controls(drive)
    model = DynamicsModel(car, 20, planar=cfg)
    commands = ((t / 1e6, DriverInput(*u)) for t, u in zip(drive.time_us[1:], controls))
    results = list(replay(model, commands))
    # 1200 N arrives on the third hold. Current pressure acts without that lag.
    for row, force in zip(results, [-300, -300, 1200 - 300 - 300]):
        assert row["ax"] == pytest.approx((force - 147) / 1500, abs=1e-10)


def test_known_wheel_force_bypasses_redline_and_gear_selection():
    car = reference_vehicle()
    car.rolling_coeff = car.cd = 0
    car.gear_ratios = [4]
    car.final_drive = 4
    model = DynamicsModel(car, 30, planar=PlanarConfig())
    assert model.step(0.02, 1, 0, 0)["ax"] == 0
    assert model.step_input(0.02, WheelForces(600, 900))["ax"] == pytest.approx(1)
    assert model.step(0.02, 1, 0, 0)["engine_torque"] == 0


@pytest.mark.parametrize("column", ["front_fy_n", "resistance_n", None])
def test_never_ignore_extra_force_measurements(tmp_path, column):
    source = tmp_path / "wheel.csv"
    dest = tmp_path / "result.csv"
    header = "t,front_fx_n,rear_fx_n,steer" + ("," + column if column else "")
    source.write_text(header + "\n0.02,-2000,-1000,0.08,-2000\n")
    cfg = {"plant": "planar", "initial": {"vx": 20, "vy": 0, "yaw_rate": 0}}
    with pytest.raises(ValueError, match="wheel force"):
        replay_csv(source, cfg, dest)
    assert not dest.exists()


@pytest.mark.parametrize("sign", [-1, 1])
@pytest.mark.parametrize(
    ("front", "x", "y", "heading", "rate"),
    [
        (-3500, 16.5766551340, 7.6861190297, 0.5309324570, 0.1513491873),
        (-2250, 16.2798042786, 8.1227317558, 0.6676059494, 0.3565962825),
        (-1500, 16.2509179983, 8.0830932000, 0.8620719027, 0.8449247813),
    ],
)
def test_braking_split_world_momentum(sign, front, x, y, heading, rate):
    # Reference integrates world position and momentum with DOP853.
    # Wheel forces are rotated to world axes and moments taken about the CG.
    import cmath

    model = DynamicsModel(initial_vx=20, planar=PlanarConfig(mu=0.55))
    model.state.heading = sign * 0.37
    cmd = WheelForces(front, -4500 - front, sign * 0.09)
    momentum = 1500 * 20 * cmath.exp(1j * model.state.heading)
    angular = 0.0
    for row in replay(model, ((i / 50, cmd) for i in range(1, 51))):
        actual = complex(row["front_x"], row["front_y"]) * cmath.exp(-1j * cmd.steer)
        assert actual.real == pytest.approx(front, abs=1e-9)
        assert row["rear_x"] == cmd.rear_fx_n
        momentum += complex(row["impulse_x"], row["impulse_y"])
        angular += row["angular_impulse"]
        s = model.state
        velocity = complex(s.vx, s.vy) * cmath.exp(1j * s.heading)
        assert abs(momentum - 1500 * velocity) < 2e-6
        assert abs(angular - 2610 * s.yaw_rate) < 1e-8
    assert s.position_x == pytest.approx(x, abs=5e-6)
    assert s.position_y == pytest.approx(sign * y, abs=5e-6)
    assert s.heading == pytest.approx(sign * heading, abs=5e-6)
    assert s.yaw_rate == pytest.approx(sign * rate, abs=5e-6)


def test_request_projection_does_not_apply_to_delivered_force():
    car = reference_vehicle()
    q = Motion(0, 0, 0, 20, 0, 0)
    cfg = PlanarConfig(mu=0.55, front_brake=3500 / 4500)
    requested = evaluate(car, cfg, q, DriverInput(0, 4500 / 11760, 0.09))
    delivered = evaluate(car, cfg, q, WheelForces(-3500, -1000, 0.09))
    assert requested.front.requested_x == pytest.approx(-3500)
    assert requested.front.fx == pytest.approx(-1934.08279277)
    assert delivered.front.fx == -3500
    assert delivered.resistance == pytest.approx(382.2)
    assert delivered.ax == pytest.approx(-3.4074770333)
    assert delivered.moment == pytest.approx(2856.163972)


@pytest.mark.parametrize(
    ("height", "front", "rear", "angle", "reason"),
    [
        (0.55, -8667.048515885455, 0, 0.5, "non-unique"),
        (0.55, -1000, -6000, 0, "no feasible"),
        (4, -6000, 0, 0, "axle lift"),
    ],
)
def test_delivered_pitch_rejections_are_atomic(height, front, rear, angle, reason):
    cfg = PlanarConfig(mu=0.9, rolling_cg_height=height)
    model = DynamicsModel(initial_vx=20, planar=cfg)
    snapshot = vars(model.state).copy()
    with pytest.raises(ValueError, match=reason):
        model.step_input(0.02, WheelForces(front, rear, angle))
    assert snapshot == vars(model.state)
    assert model.last_planar_step is None


@pytest.mark.parametrize("force", [-3000, 0, 3000])
def test_straight_transfer_excludes_road_load(force):
    cfg = PlanarConfig(rolling_cg_height=0.55)
    q = Motion(0, 0, 0, 20, 0, 0)
    e = evaluate(reference_vehicle(), cfg, q, WheelForces(force, 0))
    assert e.front.normal == pytest.approx((14700 * 1.45 - 0.55 * force) / 2.65)
    assert e.rear.normal + e.front.normal == pytest.approx(14700)
    assert e.fx == pytest.approx(force - 382.2)


@pytest.mark.parametrize("sign", [-1, 1])
@pytest.mark.parametrize(
    ("front", "x", "y", "heading", "rate"),
    [
        (-3500, 18.1542548323, 1.5598374716, 0.2249378793, 0.1887955126),
        (-2250, 18.0476204198, 1.7283850197, 0.5305779445, 0.9218363174),
        (-1500, 18.0233020782, 1.4549469909, 0.8720306021, 1.7147351341),
    ],
)
def test_prescribed_pitch_matches_world_reference(sign, front, x, y, heading, rate):
    # DOP853 in inertial axes, independent bracket on front normal load.
    cfg = PlanarConfig(mu=0.55, rolling_cg_height=0.55)
    model = DynamicsModel(initial_vx=20, planar=cfg)
    cmd = WheelForces(front, -4500 - front, sign * 0.09)
    for _ in replay(model, ((i / 50, cmd) for i in range(1, 51))):
        e = model.last_planar_step.end
        assert e.front.fx == front
        assert e.rear.fx == cmd.rear_fx_n
        assert e.front.normal + e.rear.normal == pytest.approx(14700)
        assert 2.65 * e.front.normal + 0.55 * (
            e.front.body_x + e.rear.body_x
        ) == pytest.approx(14700 * 1.45, abs=1e-7)
        for axle in [e.front, e.rear]:
            assert math.hypot(axle.fx, axle.fy) <= 0.55 * axle.normal + 1e-9
    s = model.state
    assert s.position_x == pytest.approx(x, abs=5e-6)
    assert s.position_y == pytest.approx(sign * y, abs=5e-6)
    assert s.heading == pytest.approx(sign * heading, abs=5e-6)
    assert s.yaw_rate == pytest.approx(sign * rate, abs=5e-6)
