"""Powertrain, low-speed state and tire-model applicability regressions."""

import math
from itertools import pairwise

import pytest

from vehicle_dynamics_toolkit.control import LaneChange, PurePursuit, metrics
from vehicle_dynamics_toolkit.control.closed_loop import cruise_throttle
from vehicle_dynamics_toolkit.lateral_dynamics import (
    calc_step_steer_response,
    integrate_lateral,
)
from vehicle_dynamics_toolkit.simulation import DynamicsModel, reference_vehicle
from vehicle_dynamics_toolkit.vehicle import (
    Vehicle,
    calc_wheel_force,
    simulate_acceleration,
)


def test_all_redlines_and_manual_cut():
    car = reference_vehicle()
    for gear, ratio in enumerate(car.gear_ratios, 1):
        limit = (
            math.tau * car.wheel_radius * car.max_rpm / (60 * ratio * car.final_drive)
        )
        for v in (limit - 1e-6, limit):
            assert calc_wheel_force(car, v, gear_override=gear) > 0
        assert calc_wheel_force(car, limit + 1e-6, gear_override=gear) == 0
    for v in (65, limit, limit + 1e-6, 66, 80):
        assert car.select_gear(3.6 * v) == 5
        assert (calc_wheel_force(car, v) > 0) == (v <= limit)
    model = DynamicsModel(initial_vx=66)
    with pytest.raises(ValueError, match="Insufficient drive"):
        cruise_throttle(model)
    state = model.step(0.01, 1, 0, 0)
    assert state["gear"] == 5 and state["engine_torque"] == 0
    assert state["ax"] == pytest.approx(-1.320942)
    for invalid in (-1, 6, 1.2, True):
        with pytest.raises(ValueError):
            calc_wheel_force(car, 15, gear_override=invalid)


def test_shift_policies_are_distinct():
    car = reference_vehicle()
    assert simulate_acceleration(car, dt=0.01)["time"][-1] == pytest.approx(8.19)
    model = DynamicsModel(car)
    for _ in range(1780):
        assert model.state.vx < 100 / 3.6
        model.step(0.01, 1, 0, 0)
    assert model.state.vx >= 100 / 3.6


def test_low_speed_constraint_and_partial_stop():
    model = DynamicsModel(initial_vx=0.5)
    a = model.step(0.01, 0, 0, 0.1)
    # ay is the endpoint force per mass. A single whole-step difference
    # no longer represents the endpoint derivative after substepping.
    car = model.vehicle
    af = (a["vy"] + car.cg_to_front * a["yaw_rate"]) / a["vx"] - 0.1
    ar = (a["vy"] - car.cg_to_rear * a["yaw_rate"]) / a["vx"]
    assert a["ay"] == pytest.approx(
        -(car.cornering_stiffness_f * af + car.cornering_stiffness_r * ar) / car.mass
    )
    b = model.step(0.1, 0, 1, 0.1)
    assert b["vx"] == b["vy"] == b["yaw_rate"] == 0
    assert b["ay"] == pytest.approx(-a["vy"] / 0.1)
    assert b["heading"] > a["heading"]
    c = model.step(0.1, 0, 1, 0.1)
    assert c["ay"] == 0 and c["position_y"] == b["position_y"]


@pytest.mark.parametrize(
    "kwargs",
    [
        {"wheelbase_m": 0},
        {"cg_to_front_m": 3},
        {"gear_ratios": []},
        {"gear_ratios": [1, math.nan]},
        {"trans_efficiency": 1.1},
        {"idle_rpm": 6000},
        {"cornering_stiffness_r": -1},
        {"yaw_inertia": 0},
        {"torque_curve": {}},
        {"drag_coeff": math.inf},
        {"pacejka_D_f": 0},
        {"pacejka_E_r": math.nan},
        {"engine_type": "unknown"},
    ],
)
def test_invalid_vehicle(kwargs):
    with pytest.raises(ValueError):
        Vehicle("invalid", 1500, 100, **kwargs)


def test_fractional_curve_and_separate_nonlinear_endpoint():
    car = Vehicle(
        "fractional", 1500, 100, idle_rpm=800.5, max_rpm=6200.5, max_torque_nm=251
    )
    assert car.torque_curve[6200.5] == pytest.approx(251 * 0.67)
    result = calc_step_steer_response(car, tire_model="pacejka")
    assert result["steady_state_source"] == "not_computed"
    assert result["steady_yaw_rate"] is result["steady_lateral_acc"] is None
    assert result["final_yaw_rate"] > 0


def test_tire_range_warning_preserves_unclipped_response():
    # Use simulate directly: this speed is outside the standard CLI grid.
    import numpy as np

    from vehicle_dynamics_toolkit.control import ReferencePath, s_curve, simulate

    speed = 18.4375
    path = ReferencePath(np.vstack((s_curve(length=24), [500, 3.5])))
    trace = simulate(path, PurePursuit(4), speed=speed, duration=36 / speed + 8)
    stats = metrics(trace, 24)
    assert stats["linear_range_warning"] is True
    assert stats["peak_abs_ay_g"] == pytest.approx(2.41343909)
    assert stats["peak_abs_slip_deg"] > 13
    assert sum(abs(p.lateral_acc_g or 0) > 1 for p in trace) == 222
    _, runs = LaneChange().run()
    standard = metrics(runs["limited"]["Pure Pursuit 4 m"], 24)
    assert standard["peak_abs_ay_g"] == pytest.approx(0.89236, abs=1e-5)
    assert standard["linear_range_warning"] is True
    assert (
        metrics(runs["ideal"]["Pure Pursuit 8 m"], 24)["linear_range_warning"] is False
    )


def test_launch_and_reported_torque_share_idle_for_custom_curve():
    car = Vehicle("custom", 1500, 100, torque_curve={6000: 90, 800: 80, 0: 0})
    ratio = car.gear_ratios[0] * car.final_drive
    force = calc_wheel_force(car, 0)
    assert force == pytest.approx(80 * ratio * car.trans_efficiency / car.wheel_radius)
    assert DynamicsModel(car).step(0.01, 1, 0, 0)["engine_torque"] == 80


@pytest.mark.parametrize("dt", [0.02, 0.01, 0.005, 0.001, 0.0001])
def test_low_speed_steer_reversal_and_transition(dt):
    def pulse(v):
        model = DynamicsModel(initial_vx=v)
        model.vehicle.rolling_coeff = model.vehicle.cd = 0
        return [model.step(dt, 0, 0, angle) for angle in (0.1, -0.1)]

    for boundary in (0.5, 1.0):
        center = pulse(boundary)
        for offset in (-1e-6, 1e-6):
            for state, ref in zip(pulse(boundary + offset), center, strict=True):
                for name in ("ay", "vy", "yaw_rate"):
                    assert state[name] == pytest.approx(ref[name], abs=2e-5)
    first, reverse = pulse(0.5)
    # At vanishing dt the first sample approaches Cf * steer / mass.
    assert 0 < first["ay"] <= 80000 * 0.1 / 1500
    assert -6 < reverse["ay"] < 0
    if dt == 0.0001:
        assert first["ay"] == pytest.approx(80000 * 0.1 / 1500, rel=0.02)


@pytest.mark.parametrize("method", ["euler", "rk4"])
def test_pacejka_tail_requires_both_derivatives(method):
    def run(angle, seconds):
        return calc_step_steer_response(
            reference_vehicle(), 80, angle, "pacejka", method, duration_s=seconds
        )

    short = run(3, 3)
    assert not short["tail_settled"] and short["steady_yaw_rate"] is None
    long = run(3, 15)
    assert long["tail_settled"] and long["steady_state_source"] == "numerical_tail"
    assert long["steady_yaw_rate"] == pytest.approx(21.694, abs=0.002)
    assert long["steady_lateral_acc"] == pytest.approx(0.85857, abs=1e-4)
    drift = run(6, 15)
    assert drift["tail_peak_dvy_ms2"] > 6
    assert not drift["tail_settled"] and drift["steady_lateral_acc"] is None
    assert not run(0, 0.2)["tail_settled"]


def test_low_speed_step_matches_continuous_solution_under_refinement():
    # exp([A, B*0.1; 0, 0] * 0.02) @ [0, 0, 1] for the reference
    # linear bicycle at fixed 0.5 m/s, followed by the axle force balance.
    exact = (0.02676138, 0.01848481, 0.11661318)
    errors = []
    for dt in (0.01, 0.005, 0.001, 0.0005, 0.0001):
        model = DynamicsModel(initial_vx=0.5)
        model.vehicle.cd = model.vehicle.rolling_coeff = 0
        for _ in range(round(0.02 / dt)):
            state = model.step(dt, 0, 0, 0.1)
        errors.append(
            max(abs(state[k] - v) for k, v in zip(("vy", "yaw_rate", "ay"), exact))
        )
        assert abs(state["ay"] - exact[2]) < 0.1
    assert all(a > b for a, b in pairwise(errors))
    assert errors[-1] < 0.001


@pytest.mark.parametrize("steer", [0, 0.1, -0.1])
def test_parked_steering_has_no_propulsion_or_yaw(steer):
    model = DynamicsModel()
    for _ in range(10):
        state = model.step(0.01, 0, 0, steer)
        for key in (
            "vx",
            "vy",
            "ax",
            "ay",
            "yaw_rate",
            "heading",
            "position_x",
            "position_y",
        ):
            assert state[key] == 0


@pytest.mark.parametrize("v", [1e-6, 1e-12])
def test_near_zero_work_is_bounded(v):
    car = reference_vehicle()
    vy, yaw = integrate_lateral(car, v, 0, 0, 0.1, 0.01)
    assert 0 < vy < v and 0 < yaw < v
    for tire, method in (("linear", "rk4"), ("pacejka", "euler"), ("pacejka", "rk4")):
        with pytest.raises(ValueError, match="100000 substeps"):
            integrate_lateral(car, v, 0, 0, 0.1, 0.01, tire, method)


def test_small_angle_screen_is_independent_from_settling():
    car = reference_vehicle()
    settled = calc_step_steer_response(car, 80, 3, "pacejka", "rk4", duration_s=15)
    assert settled["tail_settled"]
    assert settled["first_slip_warning_s"] == pytest.approx(0.72)
    assert settled["first_lateral_dominance_s"] is None
    drift = calc_step_steer_response(car, 80, 6, "pacejka", "rk4", duration_s=15)
    assert drift["first_slip_warning_s"] == 0
    assert drift["first_lateral_dominance_s"] == pytest.approx(4.64)
    assert drift["peak_abs_slip_deg"] > 200
    assert not drift["tail_settled"]
    assert calc_step_steer_response(car, 0, 3)["peak_abs_slip_deg"] is None
