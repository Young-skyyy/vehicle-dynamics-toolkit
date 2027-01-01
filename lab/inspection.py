"""Generate positive and negative controls from one captured showcase run."""

import csv
import json
from dataclasses import replace
from pathlib import Path

from vehicle_dynamics_toolkit.observations import (
    DROP_SLOT,
    ENGINE_ID,
    PERIOD_S,
    audit_engine_data,
    audit_showcase,
    read_capture,
)
from vehicle_dynamics_toolkit.showcase import run_showcase


def inspect_capture(directory: Path) -> dict:
    report = run_showcase(directory, plot=False)
    audit = audit_showcase(directory)
    if not report["passed"] or not audit["passed"]:
        raise ValueError(
            f"Showcase verification failed: {report['first_failures']} {audit}"
        )
    with (directory / "states.csv").open(encoding="utf8", newline="") as f:
        states = list(csv.DictReader(f))
    frames = [f for f in read_capture(directory / "can.asc") if f.can_id == ENGINE_ID]
    # Use a separate slot so that each mutation is independent of the scheduled drop.
    index = next(i for i, f in enumerate(frames) if abs(f.timestamp_s - 8) < 1e-6)
    original = frames[index]
    payload = bytearray(original.data)
    payload[4] ^= 0x40
    cases = {}
    physical = [{k: s[k] for k in ("t", "vx", "engine_rpm")} for s in states]
    for key, replacement, expected in (
        ("original", [original], None),
        ("bit_flip", [replace(original, data=bytes(payload))], "can_observation"),
        (
            "delay",
            [replace(original, timestamp_s=original.timestamp_s + 0.003)],
            "can_timing",
        ),
        ("duplicate", [original, original], "can_duplicate"),
        ("missing", [], "can_missing"),
    ):
        trial = frames[:index] + replacement + frames[index + 1 :]
        result = audit_engine_data(physical, trial, expected_drop_slots=[DROP_SLOT])
        failures = result["first_failures"]
        if (expected is None and not result["passed"]) or (
            expected
            and not any(
                f["check"] == expected
                and f["slot"] == round(original.timestamp_s / PERIOD_S)
                for f in failures
            )
        ):
            raise ValueError(f"Unexpected audit result for {key}: {result}")
        cases[key] = {
            "audit": result,
            "frames": [
                {"time": f.timestamp_s, "hex": f.data.hex(" ").upper()}
                for f in trial
                if abs(f.timestamp_s - original.timestamp_s) < 0.025
            ],
        }
    events = json.loads((directory / "events.json").read_text(encoding="utf8"))
    return {
        "engine_id": f"0x{ENGINE_ID:03X}",
        "period_s": PERIOD_S,
        "test_time_s": original.timestamp_s,
        "physical_kmh": float(states[round(original.timestamp_s / PERIOD_S) - 1]["vx"])
        * 3.6,
        "cases": cases,
        "audit": audit,
        "events": [
            e
            for e in events
            if e["event"]
            in {
                "periodic_frame_dropped",
                "can_gap_detected",
                "read_injected_dtc",
                "clear_dtc",
                "read_cleared_dtc",
            }
        ],
    }
