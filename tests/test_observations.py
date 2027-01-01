"""Mutate captured traffic without regenerating the expected signal values."""

import json
from dataclasses import replace

import pytest

from vehicle_dynamics_toolkit.can_bus import CANFrame
from vehicle_dynamics_toolkit.observations import audit_engine_data, audit_showcase
from vehicle_dynamics_toolkit.showcase import run_showcase


@pytest.fixture
def trace():
    # Fixed wire bytes independent of the toolkit's encoder and decoder.
    # 0x0FA0 * .25 = 1,000 RPM, 0x0E10 * .01 = 36 km/h.
    states = [{"t": i * 0.01, "vx": 10.0, "engine_rpm": 1000.0} for i in range(1, 5)]
    frames = [
        CANFrame(0x0C9, bytes.fromhex("00 0F A0 00 10 0E 00 00"), r["t"])
        for r in states
    ]
    return states, frames


def test_wrong_gap_and_compensating_duplicate_fail_at_same_total_count(trace):
    states, frames = trace
    assert audit_engine_data(states, frames)["passed"]
    frames[1] = frames[0]
    audit = audit_engine_data(states, frames)
    assert audit["failure_counts"] == {"can_duplicate": 1, "can_missing": 1}
    assert [(f["slot"], f["check"]) for f in audit["first_failures"]] == [
        (1, "can_duplicate"),
        (2, "can_missing"),
    ]


def test_missing_location_is_part_of_contract(trace):
    states, frames = trace
    del frames[1]
    assert audit_engine_data(states, frames, expected_drop_slots=[2])["passed"]
    assert audit_engine_data(states, frames, expected_drop_slots=[3])[
        "failure_counts"
    ] == {"can_unexpected_delivery": 1, "can_missing": 1}
    states[1]["can_rpm"] = 1000.0
    assert audit_engine_data(states, frames, expected_drop_slots=[2])[
        "failure_counts"
    ] == {"can_filled_gap": 1}


def test_timing_offset_below_half_a_period_is_not_a_lost_frame(trace):
    states, frames = trace
    frames[1] = replace(frames[1], timestamp_s=0.022)
    audit = audit_engine_data(states, frames)
    assert audit["failure_counts"] == {"can_timing": 1}
    (failure,) = audit["first_failures"]
    assert failure["t"] == 0.022 and failure["slot"] == 2
    assert failure["offset_s"] == pytest.approx(0.002)


@pytest.mark.parametrize("index,field", [(4, "speed_kmh"), (2, "rpm")])
def test_single_count_corruption_is_detected_even_at_quantization_boundary(
    trace, index, field
):
    states, frames = trace
    data = bytearray(frames[0].data)
    data[index] += 1
    frames[0] = replace(frames[0], data=bytes(data))
    (failure,) = audit_engine_data(states, frames)["first_failures"]
    assert failure["check"] == "can_observation" and failure["field"] == field
    assert failure["raw"] == failure["expected_raw"] + 1


def test_decode_mismatch_is_distinct_from_bad_wire_data(trace):
    states, frames = trace
    states[1]["can_speed_kmh"] = 12.0
    assert audit_engine_data(states, frames)["failure_counts"] == {
        "can_decoded_value": 1
    }


def test_bad_clock_and_out_of_order(trace):
    states, frames = trace
    frames[1], frames[2] = frames[2], frames[1]
    assert audit_engine_data(states, frames)["failure_counts"] == {
        "can_out_of_order": 1
    }
    states[1]["t"] = float("nan")
    with pytest.raises(ValueError, match="slot 2"):
        audit_engine_data(states, frames)


def test_audit_saved_capture_without_trusting_report(tmp_path):
    report = run_showcase(tmp_path, plot=False)
    assert report["can_trace"]["checked_frames"] == 1999
    assert audit_showcase(tmp_path)["passed"]
    capture = tmp_path / "can.asc"
    content = capture.read_text()
    line = next(x for x in content.splitlines() if " 0C9 Rx" in x)
    capture.write_text(content.replace(line, line + "\n" + line, 1))
    assert json.loads((tmp_path / "report.json").read_text())["passed"]
    assert audit_showcase(tmp_path)["failure_counts"] == {"can_duplicate": 1}


def test_short_data_and_bus_errors_do_not_abort_showcase(tmp_path):
    def inject(frame):
        if frame.can_id == 0x0C9:
            if frame.timestamp_s == 0.01:
                return replace(frame, data=frame.data[:3])
            if frame.timestamp_s == 0.02:
                return replace(frame, is_error_frame=True, error_code="CRC")
        return frame

    report = run_showcase(tmp_path, plot=False, frame_filter=inject)
    assert not report["passed"]
    expected = {"can_dlc": 1, "can_error_frame": 1, "can_missing": 1}
    assert report["can_trace"]["failure_counts"] == expected
    assert audit_showcase(tmp_path)["failure_counts"] == expected


def test_roundoff_at_clock_tolerance_and_non_engine_traffic(trace):
    states, frames = trace
    frames[3] = replace(frames[3], timestamp_s=0.040001)
    frames.insert(1, CANFrame(0x7E8, b"\x02\x50\x03", 0.01))
    assert audit_engine_data(states, frames)["passed"]
    frames.append(replace(frames[-1], timestamp_s=0.05))
    assert audit_engine_data(states, frames)["failure_counts"] == {
        "can_out_of_range": 1
    }


def test_tampered_physical_grid_is_rejected(tmp_path):
    (tmp_path / "states.csv").write_text("t,vx,engine_rpm\n0.01,0,0\n")
    with pytest.raises(ValueError, match="Expected 2000 physical samples"):
        audit_showcase(tmp_path)
