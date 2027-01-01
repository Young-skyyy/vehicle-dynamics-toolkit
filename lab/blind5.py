"""Frozen cross-platform transfer. All controls and references come from received CAN frames."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from .p0 import FROZEN, check_lock, metrics
from .road_test import FIELDS, LIMITS, STEERING_RATIO, STEPS, Drive, replay

LOCK = Path(__file__).with_name("data") / "blind5-lock.json"
SCHEMA = Path(__file__).with_name("can_event.capnp")
CHANNELS = (253, 257, 262, 134, 289)
PERIOD = 20_000_000
HISTORY = 15
# Frozen linear speed-difference comparator from published lab/data/longitudinal.json
LINEAR = (5.6979942308648805, -0.5725926794454379, 0.058117025003422515)
PILOT_HASH = "d6a18d43376a3a362ea4f29aeb6e7e151c68c8703cef1e3be3d75aa3f3b94af4"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def source_hashes():
    return {
        p.name: hashlib.sha256(p.read_bytes().replace(b"\r\n", b"\n")).hexdigest()
        for p in (
            Path(__file__),
            SCHEMA,
            Path(__file__).with_name("blind5_fetch.py"),
            LOCK.with_name("p0-lock.json"),
        )
    }


def validate(cache):
    check_lock()
    lock = json.loads(LOCK.read_text(encoding="utf8"))
    if lock["source"] != source_hashes():
        raise ValueError("Changed evaluation code")
    logs = lock["logs"]
    if len(set(logs.values())) != 18 or len(logs) != 18 or PILOT_HASH in logs.values():
        raise ValueError("Duplicate, missing or development input")
    for key, h in logs.items():
        if digest(cache / (key + ".zst")) != h:
            raise ValueError("Unpinned input " + key)
    return logs


def read_bus(path):
    import capnp

    try:
        from compression import zstd

        raw = zstd.decompress(path.read_bytes())
    except ImportError:
        import zstandard

        with zstandard.ZstdDecompressor().stream_reader(path.read_bytes()) as stream:
            raw = stream.read()
    bus = {k: [] for k in (*CHANNELS, 173, 988)}
    schema = capnp.load(str(SCHEMA))
    for event in schema.Event.read_multiple_bytes(raw):
        if event.kind != 4 or not event.valid:
            continue
        stamp = event.logMonoTime
        for f in event.can:
            if f.src == 0 and f.address in bus and len(f.dat) == 8:
                bus[f.address].append((stamp, int.from_bytes(f.dat, "little")))
    return bus


def sample(frames, t, max_age):
    clock = np.array([f[0] for f in frames], dtype=np.int64)
    if not len(clock) or np.any(np.diff(clock) < 0):
        raise ValueError("Missing or unordered stream")
    idx = np.searchsorted(clock, t, side="right") - 1
    words = np.array([f[1] for f in frames], dtype=np.uint64)
    ok = (idx >= 0) & (t - clock[idx] <= max_age)
    # Also reject a receive gap that happens to straddle two grid ticks.
    gaps = np.flatnonzero(np.diff(clock) > max_age)
    after = np.searchsorted(t, clock[gaps + 1])
    ok[after[after < len(t)]] = False
    return words[np.maximum(0, idx)], ok


def bits(word, offset, width):
    return ((word >> offset) & ((1 << width) - 1)).astype(float)


def decode(bus):
    # As-of sampling on host monotonic receive times. Never peek ahead.
    gear = 173 if bus[173] else 988
    streams = (*CHANNELS, gear)
    if any(not bus[k] for k in streams):
        return None
    first = max(bus[k][0][0] for k in streams)
    last = min(bus[k][-1][0] for k in streams)
    t = np.arange(first, last + 1, PERIOD, dtype=np.int64)
    ok = np.ones(len(t), dtype=bool)
    words = {}
    for k in streams:
        words[k], fresh = sample(bus[k], t, 75_000_000 if k == gear else 35_000_000)
        ok &= fresh
    v, esp, br, sw, ped = (words[k] for k in CHANNELS)
    # opendbc vw_mqb.dbc, little-endian fields. Reject set quality bits.
    for word, bit, width in (
        (v, 55, 1),
        (esp, 12, 3),
        (br, 12, 1),
        (sw, 15, 1),
        (ped, 20, 1),
    ):
        ok &= bits(word, bit, width) == 0
    speed = bits(v, 32, 16) * 0.01 / 3.6
    yaw = np.deg2rad(bits(esp, 40, 14) * 0.01 * (1 - 2 * bits(esp, 54, 1)))
    ax = bits(esp, 24, 10) * 0.03125 - 16
    ay = (bits(esp, 16, 8) * 0.01 - 1.27) * 9.80665
    steering = (
        np.deg2rad(bits(sw, 16, 13) * 0.1 * (1 - 2 * bits(sw, 29, 1))) / STEERING_RATIO
    )
    pedal = bits(ped, 12, 8) * 0.004
    pressure = bits(br, 16, 10) * 0.3 - 30
    ok &= (pedal <= 1) & (abs(steering) <= 0.7) & (bits(v, 32, 16) <= 65532)
    ok &= (
        (bits(esp, 40, 14) <= 16382)
        & (bits(esp, 16, 8) <= 254)
        & (bits(esp, 24, 10) <= 1021)
        & (bits(br, 16, 10) <= 1022)
    )
    forward = np.isin(
        bits(words[gear], 42 if gear == 173 else 40, 4), [8, 9, 10, 13, 14]
    )
    return (
        Drive(
            (t - first) // 1000,
            np.column_stack([speed, yaw, ax, ay]),
            pedal,
            pressure,
            steering,
        ),
        ok,
        forward,
    )


def evaluate(bus):
    data = decode(bus)
    if data is None:
        return {
            "status": "missing_stream",
            "missing": [k for k in CHANNELS if not bus[k]],
            "missing_gear": not (bus[173] or bus[988]),
        }, []
    d, ok, forward = data
    ctrl = FROZEN.controls(d)
    records = []
    counts = {"candidates": 0, "stale_or_invalid": 0, "nonforward": 0, "accepted": 0}
    for i in range(HISTORY, len(ok) - STEPS, STEPS):
        counts["candidates"] += 1
        extent = slice(i - HISTORY, i + STEPS + 1)
        if not ok[extent].all():
            counts["stale_or_invalid"] += 1
            continue
        if not forward[extent].all():
            counts["nonforward"] += 1
            continue
        w = slice(i, i + STEPS + 1)
        segment = Drive(
            *(
                a[w]
                for a in (d.time_us, d.observed, d.pedal, d.pressure_bar, d.steer_rad)
            )
        )
        run = replay(segment, ctrl[w])
        y = run.measured[0]
        v, _, ax, _ = segment.observed[0]
        ca = np.maximum(0, v + ax * np.arange(1, STEPS + 1) * 0.02)
        gain, bias, brake = LINEAR
        acc = (
            gain * segment.pedal[:-1]
            + bias
            - brake * np.maximum(0, segment.pressure_bar[:-1])
        )
        linear = np.empty(STEPS)
        state = v
        for j, a in enumerate(acc):
            state = max(0, state + 0.02 * a)
            linear[j] = state
        records.append(
            (
                run.predicted[0] - y,
                run.persistence[0] - y,
                ca - y[:, 0],
                linear - y[:, 0],
            )
        )
        counts["accepted"] += 1
    return counts, records


def summary(records):
    if not records:
        return {"windows": 0}
    plant, hold, ca, linear = map(np.stack, zip(*records))

    def score(s):
        return {
            **metrics(plant[:, s], hold[:, s]),
            "ca_speed_rmse": float(np.mean(ca[:, s] ** 2) ** 0.5),
            "linear_speed_rmse": float(np.mean(linear[:, s] ** 2) ** 0.5),
        }

    m = score(slice(None))
    return {
        "windows": len(records),
        "all": m,
        "endpoints": {str(h): score(50 * h - 1) for h in (1, 3, 5)},
        "speed_peak_over_3": int(np.sum(abs(plant[:, :, 0]).max(axis=1) > 3)),
        "within_limits": {
            k: bool(
                m[k]["rmse"] <= LIMITS[k]["rmse"]
                and m[k]["peak"] <= LIMITS[k]["max_abs_error"]
            )
            for k in FIELDS
        },
    }


def run(cache):
    keys = validate(cache)
    groups = {"Q3": [], "A3": []}
    logs = {}
    for key in keys:
        counts, records = evaluate(read_bus(cache / (key + ".zst")))
        logs[key] = {"selection": counts, **summary(records)}
        groups[key[:2]].extend(records)
    return {
        "lock_sha256": digest(LOCK),
        "logs": logs,
        "models": {k: summary(v) for k, v in groups.items()},
        "pooled": summary(groups["Q3"] + groups["A3"]),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cache", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    report = run(args.cache)
    with args.output.open("x", encoding="utf8") as f:
        json.dump(report, f, indent=2, allow_nan=False)
