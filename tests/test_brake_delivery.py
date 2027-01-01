"""Wheel-axis braking must be independent of road loads and body projection."""

import pytest

from vehicle_dynamics_toolkit.control import (
    BrakeSummary,
    ReferencePath,
    s_curve,
    simulate,
)
from vehicle_dynamics_toolkit.planar import PlanarConfig, WheelForces
from vehicle_dynamics_toolkit.simulation import DynamicsModel


@pytest.mark.parametrize("planar", [None, PlanarConfig(mu=0.45)])
def test_disjoint_brake_holds_do_not_count_last_command(planar):
    path = ReferencePath(s_curve())
    reports = []
    calls = []

    def brake(state):
        i = round(state.time_s * 100)
        calls.append(i)
        return 0.4 if i % 2 == 0 else 0.0

    def run(cb):
        return simulate(
            path,
            lambda *_: 0,
            speed=12,
            duration=0.04,
            brake=brake,
            planar=planar,
            on_braking=cb,
        )

    trace = run(reports.append)
    assert calls == [0, 1, 2, 3]
    assert trace == run(None)
    (summary,) = reports
    expected = 0.02 * 0.4 * 0.8 * 1500 * 9.8
    assert summary.duration_s == 0.02
    assert summary.requested_ns == pytest.approx(expected)
    if planar:
        assert summary.delivered_ns == pytest.approx(expected)
    else:
        assert summary.delivered_ns is None
    assert summary.vx_drop_mps == sum(
        trace[i].sample.speed_mps - trace[i + 1].sample.speed_mps for i in (0, 2)
    )
    assert summary.vx_drop_mps > expected / 1500  # road loads


@pytest.mark.parametrize("planar", [None, PlanarConfig()])
def test_no_braking_even_when_bend_unfinished(planar):
    reports = []
    trace = simulate(
        ReferencePath(s_curve()),
        lambda *_: 0.1,
        speed=12,
        duration=0.02,
        planar=planar,
        on_braking=reports.append,
    )
    assert trace[-1].reference_x_m < 12
    assert reports == [BrakeSummary(0, 0, 0, 0)]


def test_wheel_impulse_uses_stages_not_final_force():
    def run(h):
        model = DynamicsModel(initial_vx=12, planar=PlanarConfig(mu=0.45, max_step=h))
        model.step(0.01, 0, 0.5, 0.1)
        return model.last_planar_step

    step = run(0.005)
    assert 0 < step.brake_impulse_ns < 0.01 * 0.5 * 0.8 * 1500 * 9.8
    assert step.brake_impulse_ns == pytest.approx(
        run(0.0001).brake_impulse_ns, abs=1e-5
    )
    assert (
        abs(step.brake_impulse_ns + 0.01 * (step.end.front.fx + step.end.rear.fx))
        > 0.01
    )


def test_net_and_mixed_inputs_do_not_identify_brakes():
    model = DynamicsModel(initial_vx=12, planar=PlanarConfig())
    model.step_input(0.01, WheelForces(-500, -500))
    assert model.last_planar_step.brake_impulse_ns is None
    model.step(0.01, 0.2, 0.2, 0)
    assert model.last_planar_step.brake_impulse_ns is None
