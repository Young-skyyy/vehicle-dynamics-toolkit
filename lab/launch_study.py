"""Fit on one recording and evaluate the frozen launch map without changing the official report."""

import argparse
import json
from dataclasses import asdict
from pathlib import Path

import numpy as np

from .a2d2 import PUBLISHED, write_json
from .a2d2_source import ARCHIVES, load_recording
from .launch import Shape, roll, select
from .road_test import CALIBRATION, STEPS, TEST_RUNS, PedalMap, align, replay

TARGETS = {"peak_mps": 1.0, "rmse_mps": 0.3}


def train(cache, output):
    drive = align(load_recording(cache, CALIBRATION))
    best, coef, scores = select(drive)
    model = {
        "recording": CALIBRATION,
        "sha256": ARCHIVES[CALIBRATION],
        "shape": asdict(best["shape"]),
        "span": best["span"],
        "coefficients": coef.tolist(),
        "targets": TARGETS,
    }
    output.mkdir(parents=True, exist_ok=True)
    write_json(
        output / "selection.json", [{**x, "shape": asdict(x["shape"])} for x in scores]
    )
    write_json(output / "frozen.json", model)
    print(model)
    print(best)


def score(errors):
    peak = float(np.abs(errors).max())
    rms = float(np.sqrt(np.mean(errors**2)))
    return {
        "peak_mps": peak,
        "rmse_mps": rms,
        "bias_mps": float(errors.mean()),
        "max_window_rmse_mps": float(np.sqrt(np.mean(errors**2, axis=1)).max()),
        "windows_meeting_peak": int(
            (np.max(abs(errors), axis=1) <= TARGETS["peak_mps"]).sum()
        ),
        "windows_meeting_both": int(
            (
                (np.max(abs(errors), axis=1) <= TARGETS["peak_mps"])
                & (np.mean(errors**2, axis=1) <= TARGETS["rmse_mps"] ** 2)
            ).sum()
        ),
    }


def summarize(rows, versions=("baseline", "candidate", "without_creep")):
    initial = np.array([r["initial"] for r in rows])
    max_speed = np.array([r["max"] for r in rows])
    groups = {
        "all": initial >= 0,
        "low": initial < 5,
        "near_rest": initial < 0.5,
        "launch": (initial < 0.5) & (max_speed >= 0.5),
        "stopped": (initial < 0.5) & (max_speed < 0.5),
        "moving_low": (initial >= 0.5) & (initial < 5),
        "faster": initial >= 5,
    }
    result = {}
    for name, mask in groups.items():
        if not mask.any():
            continue
        selected = [r for r, ok in zip(rows, mask, strict=True) if ok]
        result[name] = {"n": len(selected)}
        for version in versions:
            errors = np.stack([r[version] for r in selected])
            i, j = np.unravel_index(np.argmax(abs(errors)), errors.shape)
            result[name][version] = {
                **score(errors),
                "worst": [selected[i]["key"], selected[i]["window"], int(j + 1)],
            }
    return result


def evaluate(cache, output):
    model = json.loads((output / "frozen.json").read_text(encoding="utf8"))
    if (
        model["recording"] != CALIBRATION
        or model["sha256"] != ARCHIVES[CALIBRATION]
        or model["targets"] != TARGETS
    ):
        raise ValueError("Unexpected calibration or targets")
    shape = Shape(**model["shape"])
    coef = np.array(model["coefficients"])
    ablated = coef.copy()
    ablated[0] = 0
    published = json.loads(PUBLISHED.read_text(encoding="utf8"))
    old = PedalMap(**published["pedal_map"])
    rows = []
    report = {"model": model, "recordings": {}}
    for key in TEST_RUNS:
        drive = align(load_recording(cache, key))
        original = replay(drive, old.controls(drive))
        candidate = roll(drive, shape, coef)
        without = roll(drive, shape, ablated)
        measured = original.measured[:, :, 0]
        delta = original.predicted[:, :, 0] - measured
        reference = published["results"][key]["metrics"]["vx"]
        np.testing.assert_allclose(
            [np.abs(delta).max(), np.sqrt(np.mean(delta**2))],
            [reference["max_abs_error"], reference["rmse"]],
            rtol=0,
            atol=1e-8,
        )
        section = []
        for i, y in enumerate(measured):
            section.append(
                {
                    "key": key,
                    "window": i + 1,
                    "initial": float(original.persistence[i, 0, 0]),
                    "max": float(y.max()),
                    "baseline": delta[i],
                    "candidate": candidate.predicted[i, :, 0] - y,
                    "without_creep": without.predicted[i, :, 0] - y,
                }
            )
        report["recordings"][key] = summarize(section)
        rows.extend(section)
        # Only diagnostic exports use the selected window numbers. Scoring above
        # includes every complete window in both recordings.
        worst = report["recordings"][key]["low"]["candidate"]["worst"][1]
        for w in sorted({worst, 113} if key == "20190401145936" else {worst}):
            i = w - 1
            row = section[i]
            report.setdefault("examples", {})[f"{key}/{w}"] = {
                k: score(row[k][None, :])
                for k in ("baseline", "candidate", "without_creep")
            }
            start = i * STEPS
            t = drive.time_us[start : start + STEPS + 1]
            np.savetxt(
                output / f"{key}-window{w}.csv",
                np.column_stack(
                    (
                        (t[:-1] - t[0]) * 1e-6,
                        (t[1:] - t[0]) * 1e-6,
                        drive.pedal[start : start + STEPS] * 100,
                        drive.pressure_bar[start : start + STEPS],
                        measured[i],
                        original.predicted[i, :, 0],
                        candidate.predicted[i, :, 0],
                        without.predicted[i, :, 0],
                    )
                ),
                delimiter=",",
                header="start_s,end_s,pedal_pct,pressure_bar,measured_mps,baseline_mps,candidate_mps,without_creep_mps",
                comments="",
            )
    report["pooled"] = summarize(rows)
    write_json(output / "comparison.json", report)
    print(
        "Both targets met on every low-speed window:",
        report["pooled"]["low"]["candidate"]["windows_meeting_both"]
        == report["pooled"]["low"]["n"],
    )
    for group, stats in report["pooled"].items():
        print(
            group,
            stats["n"],
            [
                (v, round(stats[v]["peak_mps"], 4), round(stats[v]["rmse_mps"], 4))
                for v in ("baseline", "candidate", "without_creep")
            ],
            stats["candidate"]["worst"],
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase", choices=["train", "evaluate"])
    parser.add_argument("--cache", type=Path, default=Path("build/a2d2"))
    parser.add_argument("--output", type=Path, default=Path("build/launch-study"))
    args = parser.parse_args()
    (train if args.phase == "train" else evaluate)(args.cache, args.output)
