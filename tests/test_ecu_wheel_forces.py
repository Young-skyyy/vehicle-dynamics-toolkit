"""Wheel forces carry no engine speed or gear. Never invent a CAN or UDS value."""

from dataclasses import asdict

import pytest

from vehicle_dynamics_toolkit import (
    CANBus,
    CANDiagnosticTester,
    DriverInput,
    DynamicsECU,
    DynamicsModel,
    VirtualECUNode,
)
from vehicle_dynamics_toolkit.can_demo import (
    CAN_MESSAGES,
    generate_frame,
    parse_can_frame,
    simulate_can_bus,
    simulate_can_bus_advanced,
)
from vehicle_dynamics_toolkit.diagnostics.frames import SignalUnavailable
from vehicle_dynamics_toolkit.diagnostics.uds import run_diagnostic_session
from vehicle_dynamics_toolkit.planar import PlanarConfig, WheelForces
from vehicle_dynamics_toolkit.timing import SimulationClock
from vehicle_dynamics_toolkit.vehicle import _make_default_torque_curve

FORCES = WheelForces(-3500, -1000, 0.09)
RPM = bytes.fromhex("22 00 0c")
SPEED = bytes.fromhex("22 00 0d")
UNAVAILABLE = bytes.fromhex("7f 22 31")


def frame(ecu, name):
    raw = generate_frame(name, CAN_MESSAGES[name], ecu, ecu.clock.now)
    return parse_can_frame(raw, CAN_MESSAGES[name])


def test_attach_to_wheel_force_state_and_read_without_advancing():
    model = DynamicsModel(initial_vx=20, planar=PlanarConfig())
    state = model.step_input(0.02, FORCES)
    ecu = DynamicsECU(model, clock=SimulationClock(model.state.t))
    snapshot = ecu.snapshot()
    for key in ("rpm", "engine_rpm", "gear", "engine_torque"):
        assert snapshot[key] is None
    assert ecu.handle_request(RPM) == UNAVAILABLE
    assert 0x000C not in ecu.diagnostic.did_values
    assert ecu.handle_request(bytes.fromhex("220005")).startswith(
        bytes.fromhex("620005")
    )
    steps = {step["label"]: step for step in run_diagnostic_session(ecu.diagnostic)}
    assert steps["ReadRPM"]["parsed"] is None
    assert steps["ReadSpeed"]["parsed"]["raw_value"] == round(ecu.speed / 0.01)
    for name in ("EngineData", "Transmission"):
        with pytest.raises(SignalUnavailable, match=name):
            frame(ecu, name)
    assert frame(ecu, "ABS_WheelSpeed")
    assert asdict(model.state) == state


def test_driver_wheel_driver_transition_over_can_and_uds():
    ecu = DynamicsECU(DynamicsModel(initial_vx=20, planar=PlanarConfig()))
    bus = CANBus(clock=ecu.clock)
    VirtualECUNode(ecu, bus)
    tester = CANDiagnosticTester(bus)

    def read_valid():
        state = ecu.step(0.02, DriverInput(0.4))
        assert state["gear"] == frame(ecu, "Transmission")["当前档位"] > 0
        rpm = state["engine_rpm"]
        assert rpm == state["rpm"] > 0
        assert frame(ecu, "EngineData")["发动机转速"] == pytest.approx(rpm, abs=0.25)
        assert tester.request(RPM) == bytes.fromhex("62000c") + round(rpm).to_bytes(
            2, "big"
        )
        return rpm

    old = read_valid()
    ecu.model.step_input(0.02, FORCES)
    ecu.clock.advance_to(ecu.model.state.t)
    assert tester.request(RPM) == UNAVAILABLE
    assert ecu.rpm is ecu.gear is None
    assert 0x000C not in ecu.diagnostic.did_values
    assert tester.request(SPEED) == bytes.fromhex("62000d") + round(
        ecu.speed / 0.01
    ).to_bytes(2, "big")
    vin = tester.request(bytes.fromhex("22f190"))
    assert vin.startswith(bytes.fromhex("62f190")) and len(vin) == 20
    assert tester.request(RPM) == UNAVAILABLE
    assert read_valid() != old


def test_known_zero_is_not_missing():
    ecu = DynamicsECU()
    state = ecu.step(0.02, DriverInput())
    assert state["rpm"] == state["gear"] == 0
    assert ecu.handle_request(RPM) == bytes.fromhex("62000c0000")
    assert frame(ecu, "EngineData")["发动机转速"] == 0
    assert frame(ecu, "Transmission")["当前档位"] == 0


@pytest.mark.parametrize("advanced", [False, True])
def test_periodic_senders_keep_available_frames(advanced):
    class ForceSource(DynamicsECU):
        def update(self, dt_s):
            self.model.step_input(dt_s, FORCES)
            self.clock.advance_to(self.model.state.t)

    ecu = ForceSource(DynamicsModel(initial_vx=20, planar=PlanarConfig()))
    bus = CANBus(clock=ecu.clock)
    if advanced:
        result = simulate_can_bus_advanced(
            0.1, ecu=ecu, bus=bus, error_rate=0, asc_log=None, dbc_path=None
        )
        assert result["total_frames"] == 6
    else:
        assert simulate_can_bus(0.1, ecu=ecu, bus=bus)["total_messages"] == 6
    ids = [f.can_id for f in bus.history()]
    assert ids.count(CAN_MESSAGES["ABS_WheelSpeed"]["id"]) == 5
    assert ids.count(CAN_MESSAGES["BatteryStatus"]["id"]) == 1
    assert len(ids) == 6


def test_fractional_torque_endpoints_are_preserved():
    curve = _make_default_torque_curve(200.5, 800.25, 5999.75)
    assert (min(curve), max(curve)) == (800.25, 5999.75)
    assert curve[800.25] == 0.30 * 200.5
    assert curve[5999.75] == 0.67 * 200.5
