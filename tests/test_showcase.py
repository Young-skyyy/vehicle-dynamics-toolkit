"""Injected faults must be visible in the showcase report."""
import json
from vehicle_dynamics_toolkit.can_bus import CANFrame
from vehicle_dynamics_toolkit.showcase import run_showcase


def test_corrupted_physical_can_signal_cannot_pass(tmp_path):
    def corrupt(frame):
        if frame.can_id == 0x0C9:
            data = bytearray(frame.data)
            data[4] ^= 255  # speed's least significant byte in the teaching DBC
            return CANFrame(frame.can_id, bytes(data), frame.timestamp_s)
        return frame
    report = run_showcase(tmp_path, plot=False, frame_filter=corrupt)
    assert not report["passed"]
    assert any(f["check"] == "can_observation" for f in report["first_failures"])
    assert not json.loads((tmp_path / "report.json").read_text())["passed"]


def test_missing_diagnostic_fault_is_a_failure(tmp_path, monkeypatch):
    from vehicle_dynamics_toolkit.ecu import DynamicsECU
    monkeypatch.setattr(DynamicsECU, "inject_fault", lambda *args: None)
    report = run_showcase(tmp_path, plot=False)
    assert not report["passed"]
    assert any(f["check"] == "fault_detected" for f in report["first_failures"])
