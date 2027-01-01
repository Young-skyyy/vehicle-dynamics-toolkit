"""Regenerate deterministic scenario outputs and check the exported evidence."""

import csv
import json

import pytest

from scripts import compare_py_cpp as parity
from vehicle_dynamics_toolkit.showcase import run_showcase


def test_reference_contains_real_launch_and_both_turns(tmp_path):
    _, ref = parity.generate_reference(tmp_path)
    data = parity.read_records(ref)
    assert len({row["case"] for row in data}) == 12
    assert max(row["vx"] for row in data if row["case"].startswith("launch")) > 5
    assert max(row["yaw_rate"] for row in data if row["case"].startswith("left")) > 0
    assert min(row["yaw_rate"] for row in data if row["case"].startswith("right")) < 0


@pytest.fixture(scope="module")
def showcase(tmp_path_factory):
    folder = tmp_path_factory.mktemp("showcase")
    return folder, run_showcase(folder, plot=False)


def test_showcase_records_physical_inputs_fault_detection_and_recovery(showcase):
    folder, report = showcase
    assert report["passed"], report["first_failures"]
    assert report["samples"] == 2000
    assert report["fmu"] == "NOT_RUN"
    assert report["received_periodic_frames"] == 1999
    assert report["detected_can_gaps"] == 1
    assert report["peak_speed_kmh"] > 20 and report["final_speed_kmh"] == 0
    assert report["real_vehicle_accuracy"] == "NOT_VALIDATED"
    with (folder / "states.csv").open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert {r["phase"] for r in rows} == {"launch", "turn", "coast", "brake_to_stop"}
    assert sum(r["can_speed_kmh"] == "" for r in rows) == 1
    assert all(r["fmu_vx_m_s"] == "" for r in rows)
    assert float(rows[-1]["t"]) == report["duration_s"]
    events = json.loads((folder / "events.json").read_text())
    names = {e["event"] for e in events}
    assert {
        "read_vin_over_isotp",
        "can_gap_detected",
        "read_injected_dtc",
        "clear_dtc",
        "read_cleared_dtc",
    } <= names
    assert (folder / "signals.dbc").is_file()
    assert "7E0 Rx" in (folder / "can.asc").read_text()
    assert "7E8 Rx" in (folder / "can.asc").read_text()


def test_showcase_is_reproducible(showcase, tmp_path):
    folder, report = showcase
    assert run_showcase(tmp_path, plot=False) == report
    for file in ("states.csv", "events.json", "can.asc", "report.json"):
        assert (folder / file).read_bytes() == (tmp_path / file).read_bytes()
