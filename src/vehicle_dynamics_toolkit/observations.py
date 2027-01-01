"""Check a deterministic EngineData capture against physical states.

Run python -m vehicle_dynamics_toolkit.observations <showcase-directory>
to audit states.csv and can.asc without running the model or reading report.json.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from collections import Counter
from collections.abc import Iterable, Iterator, Mapping, Sequence
from pathlib import Path

from .network.can_bus import CANFrame

ENGINE_ID = 0x0C9
PERIOD_S = 0.01
SHOWCASE_SAMPLES = 2000
DROP_SLOT = 900
# Absolute timestamps in showcase ASC files are printed to six decimals.
TOLERANCE_S = 1e-6
CLOCK_EPSILON_S = (
    1e-12  # Avoid rejecting a timestamp exactly on the tolerance boundary.
)


def audit_engine_data(
    states: Sequence[Mapping[str, float | str]],
    frames: Iterable[CANFrame],
    *,
    expected_drop_slots: Iterable[int] = (),
) -> dict:
    """Match received frames to one-based 10 ms slots on a shared clock.

    Physical t, vx and engine_rpm are the only reference columns. Unrelated
    traffic is ignored. Frames outside the timing window fail even if their
    payload matches. A delay of a full period cannot be uniquely identified
    without a sequence number, so report the observed slot violations.
    """
    drops = set(expected_drop_slots)
    if not states or any(i < 1 or i > len(states) for i in drops):
        raise ValueError("Expected nonempty states and drop slots within the trace")
    for slot, row in enumerate(states, 1):
        t, vx, rpm = (float(row[k]) for k in ("t", "vx", "engine_rpm"))
        if (
            not all(math.isfinite(x) for x in (t, vx, rpm))
            or abs(t - slot * PERIOD_S) > TOLERANCE_S + CLOCK_EPSILON_S
        ):
            raise ValueError(f"Invalid physical sample in slot {slot}")

    seen: set[int] = set()
    counts: Counter[str] = Counter()
    failures: list[dict] = []
    maxima = {"speed_kmh": 0.0, "rpm": 0.0}
    max_offset = 0.0
    checked = 0
    previous = -math.inf

    def fail(name: str, index: int, actual_time: float, **extra: object) -> None:
        counts[name] += 1
        if len(failures) < 20:
            failures.append(
                {
                    "check": name,
                    "slot": index,
                    "t": actual_time,
                    "expected_t": index * PERIOD_S,
                    **extra,
                }
            )

    for frame in frames:
        if frame.can_id != ENGINE_ID:
            continue
        timestamp = frame.timestamp_s
        if not math.isfinite(timestamp):
            raise ValueError("Non-finite EngineData timestamp")
        slot = round(timestamp / PERIOD_S)
        if timestamp < previous:
            fail("can_out_of_order", slot, timestamp, previous_t=previous)
        previous = timestamp
        if not 1 <= slot <= len(states):
            fail("can_out_of_range", slot, timestamp)
            continue
        offset = timestamp - slot * PERIOD_S
        max_offset = max(max_offset, abs(offset))
        if abs(offset) > TOLERANCE_S + CLOCK_EPSILON_S:
            fail("can_timing", slot, timestamp, offset_s=offset)
        if frame.is_error_frame:
            fail("can_error_frame", slot, timestamp, code=frame.error_code)
            continue
        if slot in seen:
            fail("can_duplicate", slot, timestamp)
        seen.add(slot)
        if slot in drops:
            fail("can_unexpected_delivery", slot, timestamp)
        if len(frame.data) != 8:
            fail("can_dlc", slot, timestamp, actual=len(frame.data), expected=8)
            continue
        # Decode the wire contract independently of the producer's DBC helpers.
        # The fixture truncates non-negative signal values before packing.
        state = states[slot - 1]
        checked += 1
        for field, target, quantum, raw in (
            (
                "speed_kmh",
                float(state["vx"]) * 3.6,
                0.01,
                int.from_bytes(frame.data[4:6], "little"),
            ),
            (
                "rpm",
                float(state["engine_rpm"]),
                0.25,
                int.from_bytes(frame.data[1:3], "big"),
            ),
        ):
            value = raw * quantum
            error = abs(value - target)
            maxima[field] = max(maxima[field], error)
            recorded = state.get(f"can_{field}")
            if recorded is not None and (
                recorded == ""
                or not math.isclose(float(recorded), value, abs_tol=1e-9, rel_tol=0.0)
            ):
                fail(
                    "can_decoded_value",
                    slot,
                    timestamp,
                    field=field,
                    recorded=recorded,
                    wire=value,
                )
            if target < 0 or raw != int(target / quantum):
                fail(
                    "can_observation",
                    slot,
                    timestamp,
                    field=field,
                    expected=target,
                    actual=value,
                    error=error,
                    raw=raw,
                    expected_raw=int(target / quantum),
                )
    for slot in range(1, len(states) + 1):
        if slot in drops and any(
            states[slot - 1].get(key, "") != "" for key in ("can_speed_kmh", "can_rpm")
        ):
            fail("can_filled_gap", slot, slot * PERIOD_S)
        if slot not in drops and slot not in seen:
            fail("can_missing", slot, slot * PERIOD_S)

    return {
        "passed": not counts,
        "checked_frames": checked,
        "expected_drop_slots": sorted(drops),
        "max_offset_s": max_offset,
        "max_abs_error": maxima,
        "failure_counts": dict(counts),
        "first_failures": failures,
    }


def read_capture(path: Path) -> Iterator[CANFrame]:
    """Read only the classic CAN Rx records written by the showcase."""
    with path.open(encoding="utf-8") as stream:
        for line_no, line in enumerate(stream, 1):
            if line.startswith("// error-frame "):
                _, _, timestamp, identifier, code = line.rstrip().split(maxsplit=4)
                yield CANFrame(
                    int(identifier, 16), b"", float(timestamp), True, json.loads(code)
                )
                continue
            if line.startswith(
                (
                    "date ",
                    "base ",
                    "internal ",
                    "//",
                    "Begin Triggerblock",
                    "End Triggerblock",
                )
            ):
                continue
            fields = line.split()
            if len(fields) < 6 or fields[1] != "1" or fields[3:5] != ["Rx", "d"]:
                raise ValueError(f"Unexpected ASC record at line {line_no}")
            payload = bytes.fromhex(" ".join(fields[6:]))
            if len(payload) != int(fields[5]):
                raise ValueError(f"ASC length mismatch at line {line_no}")
            yield CANFrame(int(fields[2], 16), payload, float(fields[0]))


def audit_showcase(directory: Path) -> dict:
    """Recheck persisted data with a fixed scenario contract, independent of reported scores."""
    with (directory / "states.csv").open(encoding="utf-8", newline="") as stream:
        states = list(csv.DictReader(stream))
    if len(states) != SHOWCASE_SAMPLES:
        raise ValueError(
            f"Expected {SHOWCASE_SAMPLES} physical samples, got {len(states)}"
        )
    return audit_engine_data(
        states, read_capture(directory / "can.asc"), expected_drop_slots=[DROP_SLOT]
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    try:
        audit = audit_showcase(parser.parse_args().directory)
    except (OSError, ValueError, TypeError, KeyError, OverflowError, csv.Error) as exc:
        audit = {"passed": False, "error": str(exc)}
    print(json.dumps(audit, indent=2, allow_nan=False))
    return 0 if audit["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
