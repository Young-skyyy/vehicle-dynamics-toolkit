"""Retrospective window triage for the original Audi evaluation split."""

import argparse
import json
import math
from dataclasses import asdict
from pathlib import Path

import numpy as np

from vehicle_dynamics_toolkit.lateral_dynamics import integrate_lateral

from . import longitudinal
from .a2d2 import PUBLISHED, verify, write_json
from .a2d2_source import ARCHIVES, load_recording
from .road_test import (
    CALIBRATION,
    FIELDS,
    LIMITS,
    STEPS,
    TEST_RUNS,
    align,
    calibrate,
    q7_proxy,
    replay,
    summarize,
)

REPORT = PUBLISHED.with_name("diagnostics.json")
FEATURES = ("initial_mps", "pedal_mean", "positive_bar_mean", "abs_steer_mean_rad")


def cluster(x, k=6, *, seed=42):
    """Standardized descriptive k-means, with deterministic restarts."""
    x = np.asarray(x, dtype=float)
    if x.ndim != 2 or not len(x) or not np.isfinite(x).all() or k < 1:
        raise ValueError("Invalid clustering data")
    scale = x.std(axis=0)
    z = (x - x.mean(axis=0)) / np.where(scale > 1e-10, scale, 1)
    unique = np.unique(z, axis=0)
    k = min(k, len(unique))
    rng = np.random.default_rng(seed)
    best = np.inf
    for _ in range(16):
        centers = unique[rng.choice(len(unique), k, replace=False)]
        for _ in range(100):
            distances = ((z[:, None] - centers) ** 2).sum(axis=2)
            labels = distances.argmin(axis=1)
            updated = np.array([z[labels == j].mean(axis=0) for j in np.unique(labels)])
            if np.array_equal(centers, updated):
                break
            centers = updated
        else:
            raise ValueError("Clustering did not converge")
        cost = ((z - centers[labels]) ** 2).sum()
        if cost < best:
            best = cost
            order = sorted(range(len(centers)), key=lambda j: tuple(centers[j]))
            chosen = np.argsort(order)[labels] + 1
    return chosen


def features(drive, n):
    ticks = np.arange(n * STEPS).reshape(n, STEPS)
    return np.column_stack(
        (
            drive.observed[ticks[:, 0], 0],
            drive.pedal[ticks].mean(axis=1),
            np.maximum(drive.pressure_bar[ticks], 0).mean(axis=1),
            np.abs(drive.steer_rad[ticks]).mean(axis=1),
        )
    )


def screen(residuals, bounds):
    """Peak flags use exact project limits. Window RMSE is a review cue only."""
    if any(e.shape != (STEPS,) or not np.isfinite(e).all() for e in residuals.values()):
        raise ValueError("Expected complete finite residuals")
    stats = {}
    for name, e in residuals.items():
        stats[name] = {
            "rmse": float(np.sqrt(np.mean(e**2))),
            "peak": float(np.abs(e).max()),
        }
    e = residuals["vdt"]
    i = int(np.argmax(np.abs(e)))
    base = stats["vdt"]
    # A sensitivity label requires improvement on both error measures.
    # Never use the joint ablation to credit a single mechanism.
    better = [
        name
        for name in ("no_loss", "no_delay")
        if stats[name]["rmse"] < base["rmse"] - 1e-8
        and stats[name]["peak"] < base["peak"] - 1e-8
    ]
    return {
        "improves_both": better,
        "peak_flag": base["peak"] > bounds["max_abs_error"],
        "review": base["rmse"] > bounds["rmse"],
        "peak_step": i + 1,
        "signed_peak": float(e[i]),
        "severity": max(
            base["peak"] / bounds["max_abs_error"], base["rmse"] / bounds["rmse"]
        ),
        "scores": stats,
    }


def counts(rows):
    return {
        "windows": len(rows),
        "any_peak": sum(
            any(s["peak_flag"] for s in r["signals"].values()) for r in rows
        ),
        "any_review": sum(r["severity"] > 1 for r in rows),
        "signals": {
            f: {
                "peak": sum(r["signals"][f]["peak_flag"] for r in rows),
                "rmse": sum(r["signals"][f]["review"] for r in rows),
                "new_peaks": {
                    m: sum(
                        not r["signals"][f]["peak_flag"]
                        and r["signals"][f]["scores"][m]["peak"]
                        > LIMITS[f]["max_abs_error"]
                        for r in rows
                    )
                    for m in ("no_loss", "no_delay", "neither")
                },
                "peak_after": {
                    m: sum(
                        r["signals"][f]["scores"][m]["peak"]
                        > LIMITS[f]["max_abs_error"]
                        for r in rows
                    )
                    for m in ("no_loss", "no_delay", "neither")
                },
            }
            for f in FIELDS
        },
    }


def describe(rows, matrix):
    groups = []
    labels = cluster(matrix)
    for label in np.unique(labels):
        subset = [rows[i] for i in np.flatnonzero(labels == label)]
        for r in subset:
            r["group"] = int(label)
        groups.append(
            {
                "id": int(label),
                "center": dict(
                    zip(FEATURES, matrix[labels == label].mean(axis=0).tolist())
                ),
                **counts(subset),
            }
        )
    return groups


def yaw_at_speed(drive, speed, *, historical=False):
    """Replay endpoint speeds without yaw feedback.

    Only the published historical plant imposed kinematic yaw below 1 m/s.
    The current integrator handles all forward speeds, including rest.
    """
    car = q7_proxy()
    yaw = np.empty_like(speed, dtype=float)
    dt = np.diff(drive.time_us) * 1e-6
    for w, values in enumerate(speed):
        rate = float(drive.observed[w * STEPS, 1])
        vy = car.cg_to_rear * rate
        for i, value in enumerate(values):
            j = w * STEPS + i
            steer, vx = float(drive.steer_rad[j]), float(value)
            if historical and vx < 1:
                rate = vx * math.tan(steer) / car.wheelbase
                vy = car.cg_to_rear * rate
            else:
                vy, rate = integrate_lateral(car, vx, vy, rate, steer, float(dt[j]))
            yaw[w, i] = rate
    return yaw


def diagnose(cache):
    road = json.loads(PUBLISHED.read_text(encoding="utf8"))
    reference = json.loads(longitudinal.REPORT.read_text(encoding="utf8"))
    verify(ARCHIVES, road["archive_sha256"])
    verify(LIMITS, road["limits"])
    model = calibrate(align(load_recording(cache, CALIBRATION)))
    verify(asdict(model), road["pedal_map"])
    rows, blocks = [], []
    for key in TEST_RUNS:
        drive = align(load_recording(cache, key))
        residuals = {}
        for name, variant in longitudinal.variants_for(model, ablate=True).items():
            run = replay(drive, variant.controls(drive))
            if name == "vdt":
                reproduced = yaw_at_speed(drive, run.predicted[:, :, 0], historical=True)
                if not np.allclose(
                    reproduced, run.predicted[:, :, 1], atol=1e-10, rtol=0
                ):
                    raise ValueError("Lateral replay disagrees with the original plant")
                conditional = (
                    yaw_at_speed(drive, run.measured[:, :, 0], historical=True) - run.measured[:, :, 1]
                )
                if not np.isfinite(conditional).all():
                    raise ValueError("Non-finite conditional yaw error")
                verify(summarize(run)["metrics"], road["results"][key]["metrics"])
            residuals[name] = run.predicted - run.measured
            verify(
                longitudinal.score(residuals[name][:, :, 0]),
                reference["train_to_test"][CALIBRATION][key]["models"][name],
            )
        n = len(residuals["vdt"])
        blocks.append(features(drive, n))
        for w in range(n):
            signals = {}
            for j, field in enumerate(FIELDS):
                errors = {m: e[w, :, j] for m, e in residuals.items()}
                signals[field] = screen(errors, LIMITS[field])
            signals["yaw_rate"]["measured_speed_diagnostic"] = {
                "peak": float(np.abs(conditional[w]).max()),
                "rmse": float(np.sqrt(np.mean(conditional[w] ** 2))),
            }
            rows.append(
                {
                    "drive": key,
                    "window": w + 1,
                    "signals": signals,
                    "severity": max(s["severity"] for s in signals.values()),
                }
            )
    groups = describe(rows, np.vstack(blocks))
    rows.sort(key=lambda r: -r["severity"])
    summary = {
        "calibration": CALIBRATION,
        "archives": ARCHIVES,
        "limits": LIMITS,
        "all": counts(rows),
        "yaw_peak_with_measured_speed": sum(
            r["signals"]["yaw_rate"]["measured_speed_diagnostic"]["peak"]
            > LIMITS["yaw_rate"]["max_abs_error"]
            for r in rows
        ),
        "drives": {k: counts([r for r in rows if r["drive"] == k]) for k in TEST_RUNS},
        "groups": groups,
    }
    return summary, rows


def render(summary, rows):
    template = Path(__file__).with_name("diagnostics.html").read_text(encoding="utf8")
    data = json.dumps([summary, rows], allow_nan=False, separators=(",", ":")).replace(
        "<", "\\u003c"
    )
    return template.replace("/*REPORT*/", data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cache", type=Path, default=Path("build/a2d2"))
    parser.add_argument("--output", type=Path, default=Path("build/diagnostics"))
    parser.add_argument("--verify", action="store_true")
    args = parser.parse_args()
    summary, rows = diagnose(args.cache)
    if args.verify:
        verify(summary, json.loads(REPORT.read_text(encoding="utf8")))
    args.output.mkdir(parents=True, exist_ok=True)
    write_json(args.output / "summary.json", summary)
    write_json(args.output / "windows.json", rows)
    (args.output / "index.html").write_text(render(summary, rows), encoding="utf8")
    print(summary["all"])
    print((args.output / "index.html").resolve())


if __name__ == "__main__":
    main()
