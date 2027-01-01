"""Cross-record speed comparisons. Only the original split is a primary result."""

import argparse
import json
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np

from .a2d2 import PUBLISHED, verify, write_json
from .a2d2_source import ARCHIVES, load_recording
from .identification import condition
from .road_test import (
    CALIBRATION,
    HZ,
    LAGS,
    LIMITS,
    STEPS,
    TEST_RUNS,
    PedalMap,
    align,
    calibrate,
    calibration_data,
    profile,
    replay,
)

REPORT = PUBLISHED.with_name("longitudinal.json")
RECORDS = (CALIBRATION, *TEST_RUNS)


def fit_linear(drive):
    """Fit dv/dt = gain * delayed pedal + intercept - gain_p * pressure."""
    start = np.arange(max(LAGS), len(drive.time_us) - HZ, HZ)
    if len(start) < 3:
        raise ValueError("Insufficient complete identification intervals")
    ticks = start[:, None] + np.arange(HZ)
    dt = np.diff(drive.time_us)[ticks] * 1e-6
    duration = dt.sum(axis=1)
    weights = dt / duration[:, None]
    v = drive.observed[:, 0]
    target = (v[start + HZ] - v[start]) / duration
    pressure = (weights * np.maximum(drive.pressure_bar[ticks], 0)).sum(axis=1)
    designs = {}
    for lag in LAGS:
        pedal = (weights * drive.pedal[ticks - lag]).sum(axis=1)
        designs[lag] = np.column_stack((pedal, np.ones(len(start)), -pressure))
    # This empirical regression allows a signed intercept, including at rest.
    candidates, curve = [], {}
    for lag, x in designs.items():
        coefficients, _, rank, _ = np.linalg.lstsq(x, target, rcond=None)
        if rank != 3 or not np.isfinite(coefficients).all():
            curve[str(lag)] = None
            continue
        loss = float(np.sqrt(np.mean((x @ coefficients - target) ** 2)))
        curve[str(lag)] = loss
        candidates.append((loss, lag, coefficients))
    if not candidates:
        raise ValueError("No full-rank linear design")
    _, lag, (pedal_gain, intercept, pressure_gain) = min(candidates)
    return {
        "seconds_count": len(start),
        "pedal_mps2": float(pedal_gain),
        "intercept_mps2": float(intercept),
        "pressure_mps2_per_bar": float(pressure_gain),
        "lag_steps": lag,
        "train_rmse_mps2": curve,
        "design": condition(designs[lag]),
    }


def fit_matched(drive):
    """Same moving rows, IMU observations, lag grid and sign rules as VDT."""
    idx, _, _ = calibration_data(drive)
    designs = {
        lag: np.column_stack(
            (
                drive.pedal[idx - lag],
                -np.ones(len(idx)),
                -np.maximum(drive.pressure_bar[idx], 0),
            )
        )
        for lag in LAGS
    }
    # Net acceleration has no separate drag term in this comparator.
    params, curve = profile(designs, drive.observed[idx, 2])
    return {
        "samples": len(idx),
        "pedal_mps2": params.throttle_gain,
        "intercept_mps2": -params.lift_deceleration,
        "pressure_mps2_per_bar": params.pressure_gain,
        "lag_steps": params.lag_steps,
        "train_rmse_mps2": curve,
    }


def baselines(drive, fit):
    n = (len(drive.time_us) - 1) // STEPS
    if not n:
        raise ValueError("No complete replay window")
    ticks = np.arange(n * STEPS).reshape(n, STEPS)
    dt = np.diff(drive.time_us)[ticks] * 1e-6
    initial = drive.observed[ticks[:, 0]]
    speed = initial[:, :1]
    ca = speed + initial[:, 2:3] * dt.cumsum(axis=1)
    pedal = drive.pedal[np.maximum(0, ticks - fit["lag_steps"])]
    accel = (
        fit["pedal_mps2"] * pedal
        + fit["intercept_mps2"]
        - fit["pressure_mps2_per_bar"] * np.maximum(drive.pressure_bar[ticks], 0)
    )
    linear = np.empty_like(dt)
    state = speed[:, 0]
    for i in range(STEPS):
        state = np.maximum(0, state + dt[:, i] * accel[:, i])
        linear[:, i] = state
    return {
        "hold": np.broadcast_to(speed, dt.shape),
        "constant_ax": np.maximum(0, ca),
        "linear": linear,
    }


def variants_for(model, *, ablate):
    variants = {"vdt": model}
    if ablate:
        variants.update(
            no_loss=replace(model, lift_deceleration=0),
            no_delay=replace(model, lag_steps=0),
            neither=replace(model, lift_deceleration=0, lag_steps=0),
        )
    return variants


def errors(drive, fit, *, ablate):
    predictions = baselines(drive, fit["linear"])
    if "matched_imu" in fit:
        predictions["matched_imu"] = baselines(drive, fit["matched_imu"])["linear"]
    model = PedalMap(**fit["plant"])
    for name, variant in variants_for(model, ablate=ablate).items():
        run = replay(drive, variant.controls(drive))
        predictions[name] = run.predicted[:, :, 0]
    return {k: v - run.measured[:, :, 0] for k, v in predictions.items()}


def score(error):
    if not np.isfinite(error).all():
        raise ValueError("Non-finite speed residual")
    bounds = LIMITS["vx"]
    rmse = float(np.sqrt(np.mean(error**2)))
    peak = float(np.abs(error).max())
    return {
        "rmse": rmse,
        "bias": float(error.mean()),
        "peak": peak,
        "endpoint_rmse": {
            str(t): float(np.sqrt(np.mean(error[:, t * HZ - 1] ** 2)))
            for t in (1, 3, 5)
        },
        "windows_over_peak": int(
            (np.abs(error).max(axis=1) > bounds["max_abs_error"]).sum()
        ),
        "within_speed_limits": rmse <= bounds["rmse"]
        and peak <= bounds["max_abs_error"],
    }


def summarize(errors):
    return {
        "windows": len(errors["vdt"]),
        "models": {k: score(v) for k, v in errors.items()},
    }


def attribution(errors, initial):
    """Partition original SSE and estimate paired changes in MSE on fixed windows."""
    total = np.sum(errors["vdt"] ** 2)
    low = initial < 0.5
    groups = {}
    for name, mask in (("below_0.5", low), ("at_least_0.5", ~low)):
        if not mask.any():
            continue
        mse = {k: float(np.mean(v[mask] ** 2)) for k, v in errors.items()}
        groups[name] = {
            "windows": int(mask.sum()),
            "vdt_sse_share": float(np.sum(errors["vdt"][mask] ** 2) / total)
            if total
            else None,
            "mse": mse,
            "loss_removal_delta": mse["no_loss"] - mse["vdt"],
            "delay_removal_delta": mse["no_delay"] - mse["vdt"],
            "interaction": mse["neither"]
            - mse["no_loss"]
            - mse["no_delay"]
            + mse["vdt"],
        }
    return groups


def paired_interval(primary, block=6, draws=2000, seed=42):
    """Circular paired blocks within each recording. Never resample across drives."""
    rng = np.random.default_rng(seed)
    sums = np.zeros((draws, 2))
    count = 0
    for e in primary.values():
        mse = np.column_stack([(e[k] ** 2).mean(axis=1) for k in ("vdt", "linear")])
        n = len(mse)
        count += n
        starts = rng.integers(n, size=(draws, (n + block - 1) // block))
        idx = (starts[:, :, None] + np.arange(block)) % n
        sums += mse[idx.reshape(draws, -1)[:, :n]].sum(axis=1)
    vdt, linear = np.sqrt(sums / count).T
    return {
        "block_windows": block,
        "draws": draws,
        "seed": seed,
        "vdt_minus_linear_rmse_p025_p975": np.quantile(
            vdt - linear, [0.025, 0.975]
        ).tolist(),
    }


def study(drives):
    fits, transfer, primary = {}, {}, {}
    for train in RECORDS:
        source = drives[train]
        fit = {"plant": asdict(calibrate(source)), "linear": fit_linear(source)}
        if train == CALIBRATION:
            fit["matched_imu"] = fit_matched(source)
        fits[train] = fit
        transfer[train] = {}
        for test in RECORDS:
            if test == train:
                continue
            e = errors(drives[test], fit, ablate=train == CALIBRATION)
            transfer[train][test] = summarize(e)
            if train == CALIBRATION:
                primary[test] = e
    pooled = {
        k: np.concatenate([primary[t][k] for t in TEST_RUNS])
        for k in primary[TEST_RUNS[0]]
    }
    initial = np.concatenate(
        [
            drives[t].observed[: len(primary[t]["vdt"]) * STEPS : STEPS, 0]
            for t in TEST_RUNS
        ]
    )
    return {
        "archives": ARCHIVES,
        "primary_train": CALIBRATION,
        "primary_test": list(TEST_RUNS),
        "speed_limits": LIMITS["vx"],
        "fits": fits,
        "train_to_test": transfer,
        "primary_pooled": summarize(pooled),
        "primary_by_start": attribution(pooled, initial),
        "primary_paired": paired_interval(primary),
        "matched_paired": paired_interval(
            {
                k: {"vdt": e["vdt"], "linear": e["matched_imu"]}
                for k, e in primary.items()
            }
        ),
    }


def check_original(report):
    road = json.loads(PUBLISHED.read_text(encoding="utf8"))
    verify(report["fits"][CALIBRATION]["plant"], road["pedal_map"])
    groups = {
        **report["train_to_test"][CALIBRATION],
        "pooled": report["primary_pooled"],
    }
    for key, group in groups.items():
        ref = road["results"][key]
        verify(group["windows"], ref["windows"])
        for name, metric in (("hold", "persistence_rmse"), ("vdt", "rmse")):
            stats = group["models"][name]
            verify(stats["rmse"], ref["metrics"]["vx"][metric])
            for t, value in stats["endpoint_rmse"].items():
                verify(value, ref["horizons"][t]["vx"][metric])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cache", type=Path, default=Path("build/a2d2"))
    parser.add_argument("--output", type=Path)
    parser.add_argument("--verify", action="store_true")
    args = parser.parse_args()
    drives = {k: align(load_recording(args.cache, k)) for k in RECORDS}
    report = study(drives)
    check_original(report)
    if args.verify:
        verify(report, json.loads(REPORT.read_text(encoding="utf8")))
        print("Reproduced longitudinal comparisons.")
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        write_json(args.output, report)
    for name, stats in report["primary_pooled"]["models"].items():
        print(f"{name:12} RMSE {stats['rmse']:.4f}  peak {stats['peak']:.4f} m/s")


if __name__ == "__main__":
    main()
