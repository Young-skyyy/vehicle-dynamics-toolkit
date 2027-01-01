"""Retrospective paired calibration and reset-phase audit on VDT cf12bbb."""

import argparse
import json
from pathlib import Path

import numpy as np

from lab.a2d2_source import load_recording
from lab.identification import matched_intervals
from lab.longitudinal import baselines, fit_linear, paired_interval
from lab.road_test import (
    CALIBRATION,
    HZ,
    LAGS,
    LIMITS,
    STEPS,
    TEST_RUNS,
    Drive,
    align,
    calibrate,
    profile,
    replay,
)


def fit_pairs(d):
    start, plant_x, targets = matched_intervals(d)
    t = start[:, None] + np.arange(HZ)
    dt = np.diff(d.time_us)[t] * 1e-6
    duration = dt.sum(axis=1)
    w = dt / duration[:, None]
    p = (w * np.maximum(0, d.pressure_bar[t])).sum(axis=1)
    x = {
        lag: np.column_stack(((w * d.pedal[t - lag]).sum(axis=1), -np.ones(len(t)), -p))
        for lag in LAGS
    }
    y = {
        "speed": (d.observed[start + HZ, 0] - d.observed[start, 0]) / duration,
        "imu": (w * d.observed[t, 2]).sum(axis=1),
    }
    assert np.allclose(targets["imu"] - y["imu"], targets["speed"] - y["speed"])
    pairs = {"original": (calibrate(d), fit_linear(d))}
    for name, target in y.items():
        m, _ = profile(x, target)
        pairs[name] = (
            profile(plant_x, targets[name])[0],
            {
                "lag_steps": m.lag_steps,
                "pedal_mps2": m.throttle_gain,
                "intercept_mps2": -m.lift_deceleration,
                "pressure_mps2_per_bar": m.pressure_gain,
            },
        )
    return pairs, len(start)


def rms(e):
    return float(np.sqrt(np.mean(e**2)))


def phase(d, ctrl, offset, n):
    end = offset + n * STEPS + 1
    clipped = Drive(
        *(
            a[offset:end]
            for a in (d.time_us, d.observed, d.pedal, d.pressure_bar, d.steer_rad)
        )
    )
    run = replay(clipped, ctrl[offset:end])
    return run.predicted - run.measured


def audit(cache):
    train = align(load_recording(cache, CALIBRATION))
    pairs, n = fit_pairs(train)
    tests = {k: align(load_recording(cache, k)) for k in TEST_RUNS}
    out = {"moving_intervals": n, "pairs": {}, "reset": []}
    residuals = {}
    for name, (model, linear) in pairs.items():
        errs = {}
        for k, d in tests.items():
            run = replay(d, model.controls(d))
            errs[k] = {
                "vdt": run.predicted[:, :, 0] - run.measured[:, :, 0],
                "linear": baselines(d, linear)["linear"] - run.measured[:, :, 0],
            }
        residuals[name] = errs
        pooled = {
            m: np.concatenate([e[m] for e in errs.values()]) for m in ("vdt", "linear")
        }
        out["pairs"][name] = {
            "lags": [model.lag_steps, linear["lag_steps"]],
            "by_drive": {k: [rms(e["vdt"]), rms(e["linear"])] for k, e in errs.items()},
            "rmse": [rms(e) for e in pooled.values()],
            "peak": [float(np.abs(e).max()) for e in pooled.values()],
            "over_3": [int((np.abs(e).max(axis=1) > 3).sum()) for e in pooled.values()],
            "interval": paired_interval(errs)["vdt_minus_linear_rmse_p025_p975"],
        }
    for m in ("linear", "vdt"):
        compare = {
            k: {
                "vdt": residuals["speed"][k]["vdt"],
                "linear": residuals["original"][k][m],
            }
            for k in TEST_RUNS
        }
        out["speed_plant_minus_original_" + m] = {
            str(block): paired_interval(compare, block=block)[
                "vdt_minus_linear_rmse_p025_p975"
            ]
            for block in (3, 6, 12)
        }
    model = pairs["original"][0]
    offsets = list(range(0, STEPS, HZ))
    limits = np.array([a["max_abs_error"] for a in LIMITS.values()])
    for off in offsets:
        both = []
        for key, d in tests.items():
            count = (len(d.time_us) - 1 - max(offsets)) // STEPS
            e = phase(d, model.controls(d), off, count)
            both.append(e)
            if key == TEST_RUNS[1]:
                second = e
        peaks = np.abs(np.concatenate(both)).max(axis=1)
        row = {
            "offset_s": off // HZ,
            "windows": len(peaks),
            "any_peak": int((peaks > limits).any(axis=1).sum()),
            "per_signal": (peaks > limits).sum(axis=0).tolist(),
        }
        for w, step, j in [(48, 212, 1), (113, 250, 0)]:
            pos = (w - 1) * STEPS + step - off - 1
            win, idx = divmod(pos, STEPS)
            row[str(w)] = {
                "same_time": float(second[win, idx, j]),
                "containing_window_peak": float(abs(second[win, :, j]).max()),
            }
        out["reset"].append(row)
    return out


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cache", type=Path, default=Path("build/a2d2"))
    print(json.dumps(audit(parser.parse_args().cache), indent=2, allow_nan=False))
