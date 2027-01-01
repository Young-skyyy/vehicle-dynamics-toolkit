"""Closed-loop plant selection, timing and endpoint diagnostics."""

import math

import pytest

from vehicle_dynamics_toolkit.cli import main
from vehicle_dynamics_toolkit.control import ReferencePath, s_curve, simulate
from vehicle_dynamics_toolkit.planar import PlanarConfig
from vehicle_dynamics_toolkit.simulation import DynamicsModel
from vehicle_dynamics_toolkit.vehicle import G


def test_planar_braking_matches_direct_holds():
    config = PlanarConfig(mu=0.45)
    path = ReferencePath(s_curve())
    trace = simulate(
        path, lambda state, _: 0.1 if state.time_s == 0 else -0.05,
        speed=12, duration=0.02, planar=config, brake=lambda _: 0.5,
    )
    model = DynamicsModel(initial_vx=12, planar=config)
    assert trace[0].axle_slip_deg is None
    for row, steer in zip(trace[1:], (0.1, -0.05), strict=True):
        model.step(0.01, 0, 0.5, steer)
        end = model.last_planar_step.end
        assert row.sample.speed_mps == model.state.vx < 12
        assert row.heading == model.state.heading
        assert row.lateral_acc_g == end.ay / G
        assert row.axle_slip_deg == math.degrees(max(abs(end.front.slip), abs(end.rear.slip)))


def test_brake_schedule_validated_before_clipping():
    with pytest.raises(ValueError, match="Brake"):
        simulate(ReferencePath(s_curve()), lambda *_: 0, brake=lambda _: 1.1)


@pytest.mark.parametrize("planar", [False, True])
def test_steer_cli_selects_plant(monkeypatch, capsys, planar):
    original = DynamicsModel.step
    calls = []

    def capture(self, *args):
        result = original(self, *args)
        calls.append(self.last_planar_step is not None)
        return result

    monkeypatch.setattr(DynamicsModel, "step", capture)
    args = ["steer", "--planar"] if planar else ["steer"]
    assert main(args, factory=lambda _: {"straight": lambda *_: 0}) == 0
    assert calls == [planar] * 2200
    assert ("Planar dynamics" in capsys.readouterr().out) == planar
