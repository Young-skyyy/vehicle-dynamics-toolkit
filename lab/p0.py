"""Frozen replay on sparse Audi records and moving-origin evaluation on development drives."""

import argparse
import hashlib
import json
from dataclasses import asdict
from pathlib import Path

import numpy as np

from .a2d2_source import ARCHIVES, UNITS, load_recording
from .p0_download import MEMBERS
from .road_test import (
    FIELDS,
    HZ,
    LIMITS,
    STEERING_RATIO,
    STEPS,
    TEST_RUNS,
    Drive,
    DynamicsModel,
    PedalMap,
    align,
    q7_proxy,
    replay,
)

LOCK = Path(__file__).with_name("data") / "p0-lock.json"
HASHES = {
    "20180925101535": "826453eef78c6adb5eff29b1ed9265f7dd5bc32bc9ccb37fa2d746fa7193cad3",
    "20181107132300": "f1dd6e8136418454681d2e18ac6b64cc06328ef27a0d62e914774c3613884249",
    "20181108084007": "b8ed4925fb3b85aa40bd269953867c0b5313c48b0522f6d050cc3abc209bb53d",
}
# Published parameters, not the speed-change candidate picked after retrospective tests.
FROZEN = PedalMap(0.8803724560595475, 0.4406962130237139, 0.09449920488140916, 15)
HORIZONS = (HZ, 3 * HZ, STEPS)


def fingerprint():
    root = Path(__file__).resolve().parents[1]
    paths = [
        "lab/" + n + ".py" for n in ("p0", "p0_download", "road_test", "a2d2_source")
    ]
    paths += [
        "src/vehicle_dynamics_toolkit/" + n + ".py"
        for n in ("vehicle", "simulation", "lateral_dynamics")
    ]
    return {
        "pedal_map": asdict(FROZEN),
        "blind_members": HASHES,
        "development": ARCHIVES,
        "excluded_pilot": "20180807145028",
        "limits": LIMITS,
        "source_sha256": {
            p: hashlib.sha256(
                (root / p).read_bytes().replace(b"\r\n", b"\n")
            ).hexdigest()
            for p in paths
        },
    }


def check_lock():
    if fingerprint() != json.loads(LOCK.read_text(encoding="utf8")):
        raise ValueError("Protocol or plant changed since freeze")
    if set(HASHES) != set(MEMBERS) or {k[:8] for k in HASHES} & {
        k[:8] for k in ARCHIVES
    }:
        raise ValueError("Split overlap or member mismatch")


def metrics(error, held):
    if not np.isfinite(error).all() or not np.isfinite(held).all():
        raise ValueError("Nonfinite scored samples")
    return {
        f: {
            "rmse": float(np.sqrt(np.mean(e**2))),
            "hold_rmse": float(np.sqrt(np.mean(b**2))),
            "peak": float(np.max(abs(e))),
        }
        for f, e, b in zip(FIELDS, error.reshape(-1, 4).T, held.reshape(-1, 4).T)
    }


def sliding(d):
    """Evaluate every 50th origin, preserving pre-origin controls in all phases."""
    controls = FROZEN.controls(d)
    blocks = []
    for offset in range(0, STEPS, HZ):
        if len(d.time_us) - offset <= STEPS:
            continue
        shifted = Drive(
            *(
                v[offset:]
                for v in (d.time_us, d.observed, d.pedal, d.pressure_bar, d.steer_rad)
            )
        )
        run = replay(shifted, controls[offset:])
        blocks.append(
            (
                np.arange(len(run.measured)) * STEPS + offset,
                run.predicted - run.measured,
                run.persistence - run.measured,
            )
        )
    if not blocks:
        raise ValueError("No complete five-second window")
    starts, errors, held = (np.concatenate(x) for x in zip(*blocks))
    order = np.argsort(starts)
    if not np.array_equal(starts[order], np.arange(0, len(d.time_us) - STEPS, HZ)):
        raise ValueError("Missing or duplicate origin")
    return starts[order], errors[order], held[order]


def stability(starts, errors):
    """Count votes at identical physical timestamps, never across recordings."""
    limit = np.array([LIMITS[k]["max_abs_error"] for k in FIELDS])
    index = starts[:, None] + np.arange(1, STEPS + 1)
    coverage = np.bincount(index.ravel())
    full = coverage == STEPS // HZ
    out = {}
    for j, k in enumerate(FIELDS):
        votes = np.bincount(
            index.ravel(), weights=(abs(errors[:, :, j]) > limit[j]).ravel()
        )
        # Each original nonoverlapping window contributes at most one anchor per signal.
        anchors = []
        for i in np.flatnonzero(starts % STEPS == 0):
            step = int(np.argmax(abs(errors[i, :, j])))
            tick = int(index[i, step])
            if abs(errors[i, step, j]) <= limit[j]:
                continue
            ids = np.flatnonzero((starts < tick) & (tick <= starts + STEPS))
            anchors.append(
                {
                    "window": int(starts[i] // STEPS + 1),
                    "step": step + 1,
                    "votes": int(votes[tick]),
                    "available": len(ids),
                    "by_lead_s": [
                        [
                            float((tick - starts[a]) / HZ),
                            float(errors[a, tick - starts[a] - 1, j]),
                        ]
                        for a in ids
                    ],
                }
            )
        out[k] = {
            "fully_covered_ticks": int(full.sum()),
            "votes_histogram_0_to_5": np.bincount(
                votes[full].astype(int), minlength=6
            ).tolist(),
            "anchors": anchors,
        }
    return out


def development(cache):
    report = {}
    for key in TEST_RUNS:
        d = align(load_recording(cache, key))
        starts, e, b = sliding(d)
        legacy = replay(d, FROZEN.controls(d))
        np.testing.assert_array_equal(e[::5], legacy.predicted - legacy.measured)
        report[key] = {
            "origins": len(starts),
            "endpoints": {
                str(h // HZ): metrics(e[:, h - 1], b[:, h - 1]) for h in HORIZONS
            },
            "stability": stability(starts, e),
        }
    return report


def merge_frames(frames):
    """Merge overlapping semantic snippets by source time, rejecting conflicts."""
    signals = {}
    for name, unit in UNITS.items():
        pairs = []
        for frame in frames:
            signal = frame["flexray"].get(name)
            if not signal:
                continue
            if signal["unit"] != unit:
                raise ValueError("Unit mismatch " + name)
            pairs.extend(zip(signal["timestamps"], signal["values"], strict=True))
        a = np.asarray(pairs, dtype=float)
        if (
            a.ndim != 2
            or not np.isfinite(a).all()
            or not (a[:, 0] == np.floor(a[:, 0])).all()
        ):
            raise ValueError("Invalid " + name)
        a = a[np.argsort(a[:, 0])]
        dupe = np.diff(a[:, 0]) == 0
        if np.any(dupe & (np.diff(a[:, 1]) != 0)):
            raise ValueError("Conflicting timestamps " + name)
        signals[name] = a[np.r_[True, ~dupe]]
    return signals


def sparse(signals):
    t, v = signals["vehicle_speed"].T

    def latest(name):
        clock, x = signals[name].T
        idx = np.searchsorted(clock, t, side="right") - 1
        return np.where((idx >= 0) & (t - clock[idx] <= 15000), x[idx], np.nan)

    sign = latest("steering_angle_calculated_sign")
    angle = latest("steering_angle_calculated")
    steer = np.deg2rad(angle * (1 - 2 * sign)) / STEERING_RATIO
    steer[~np.isin(sign, [0, 1]) | (angle < 0) | (abs(steer) > 0.7)] = np.nan
    pedal = latest("accelerator_pedal") / 100
    pedal[(pedal < 0) | (pedal > 1)] = np.nan
    y = np.column_stack(
        (
            v / 3.6,
            np.deg2rad(latest("angular_velocity_omega_z")),
            latest("acceleration_x"),
            latest("acceleration_y"),
        )
    )
    return Drive(t.astype(np.int64), y, pedal, latest("brake_pressure"), steer)


def valid_origins(d, ctrl, h):
    lag = FROZEN.lag_steps
    starts = np.arange(lag, len(d.time_us) - h)

    def complete(ok, start, width):
        missed = np.r_[0, np.cumsum(~ok)]
        return missed[start + width] == missed[start]

    ok = complete(abs(np.diff(d.time_us) - 20000) <= 2500, starts - lag, lag + h)
    ok &= complete(
        np.isfinite(d.observed).all(axis=1) & (d.observed[:, 0] >= 0), starts, h + 1
    )
    ok &= complete(np.isfinite(ctrl).all(axis=1), starts, h)
    selected = []
    for i in starts[ok]:
        if not selected or i >= selected[-1] + h:
            selected.append(int(i))
    return selected


def score_sparse(d, h):
    ctrl = FROZEN.controls(d)
    starts = valid_origins(d, ctrl, h)
    if not starts:
        return {"windows": 0, "status": "insufficient_continuity"}
    car = q7_proxy()
    errors, held = [], []
    for i in starts:
        model = DynamicsModel(car, initial_vx=float(d.observed[i, 0]))
        model.state.yaw_rate = float(d.observed[i, 1])
        model.state.vy = car.cg_to_rear * model.state.yaw_rate
        for j in range(i, i + h):
            state = model.step(
                float(d.time_us[j + 1] - d.time_us[j]) * 1e-6, *map(float, ctrl[j])
            )
        errors.append([state[f] for f in FIELDS] - d.observed[i + h])
        held.append(d.observed[i] - d.observed[i + h])
    return {
        "windows": len(starts),
        "endpoint": metrics(np.array(errors), np.array(held)),
    }


def blind(cache):
    paths = {k: cache / (k + ".json") for k in HASHES}
    for k, p in paths.items():
        if hashlib.sha256(p.read_bytes()).hexdigest() != HASHES[k]:
            raise ValueError("Unpinned data " + k)
    report = {}
    for k, p in paths.items():
        d = sparse(merge_frames(json.loads(p.read_bytes())))
        report[k] = {str(h): score_sparse(d, h) for h in (5, *HORIZONS)}
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["development", "blind"])
    parser.add_argument("--cache", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    check_lock()
    result = (blind if args.mode == "blind" else development)(args.cache)
    with args.output.open("x", encoding="utf8") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)


if __name__ == "__main__":
    main()
