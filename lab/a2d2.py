"""Reproduce the road test. Downloads are opt-in. Keep all telemetry local."""

from __future__ import annotations

import argparse
import csv
import json
from dataclasses import asdict
from pathlib import Path

import numpy as np

from vehicle_dynamics_toolkit.verification.trace_validation import SI_UNITS, compare_measured_trace

from .a2d2_source import ARCHIVES, BASE_URL, load_recording
from .road_test import (
    CALIBRATION,
    FIELDS,
    HZ,
    LIMITS,
    STEERING_RATIO,
    STEPS,
    TEST_RUNS,
    Drive,
    PedalMap,
    Replay,
    align,
    calibrate,
    q7_proxy,
    replay,
    summarize,
)

PUBLISHED = Path(__file__).with_name("data") / "road-test.json"


def write_json(path: Path, data: dict):
    path.write_text(json.dumps(data, allow_nan=False, indent=2) + "\n", encoding="utf8")


def local_review(directory, key, t, controls, run, peaks):
    """Write an isolated local viewer. No inputs or traces enter the public lab."""
    count = len(run.measured) * STEPS
    starts = t[:count:STEPS]
    rows = np.column_stack(
        (
            t[1 : count + 1] - np.repeat(starts, STEPS),
            run.measured.reshape(count, -1),
            run.predicted.reshape(count, -1),
            controls[:count],
        )
    )
    payload = json.dumps(
        {
            "key": key,
            "steps": STEPS,
            "times": starts.tolist(),
            "peaks": [peaks[field] for field in FIELDS],
            "rows": np.round(rows, 6).tolist(),
        },
        separators=(",", ":"),
        allow_nan=False,
    )
    template = Path(__file__).with_name("road_review.html").read_text(encoding="utf8")
    (directory / "review.html").write_text(
        template.replace("__PAYLOAD__", payload), encoding="utf8"
    )


def export_run(
    directory: Path,
    key: str,
    drive: Drive,
    controls: np.ndarray,
    run: Replay,
    pedals: PedalMap,
):
    """Recheck the saved rows through the package's strict SI trace comparator."""
    directory.mkdir(parents=True, exist_ok=True)
    t = (drive.time_us - drive.time_us[0]) * 1e-6
    n = len(run.measured) * STEPS
    for name, values in (("reference", run.measured), ("actual", run.predicted)):
        with (directory / f"{name}.csv").open("w", encoding="utf8", newline="") as file:
            writer = csv.writer(file, lineterminator="\n")
            writer.writerow(["t", *FIELDS])
            writer.writerows(np.column_stack((t[1 : n + 1], values.reshape(n, -1))))
    with (directory / "inputs.csv").open("w", encoding="utf8", newline="") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(
            [
                "window",
                "t",
                "dt",
                "throttle",
                "brake",
                "steer_rad",
                "initial_vx",
                "initial_yaw_rate",
            ]
        )
        for j in range(n):
            initial = drive.observed[j, :2] if j % STEPS == 0 else ("", "")
            writer.writerow(
                [1 + j // STEPS, t[j], t[j + 1] - t[j], *controls[j], *initial]
            )
    metadata = {
        "kind": "measured",
        "source": f"{BASE_URL}/camera_lidar-{key}_bus_signals.tar",
        "archive_sha256": ARCHIVES[key],
        "vehicle": "Audi A2D2 Q7 e-tron, exact payload and trim unknown",
        "configuration": {
            "plant": q7_proxy().name,
            "mass_kg": q7_proxy().mass,
            "steering_ratio": STEERING_RATIO,
            "input_log": "inputs.csv",
            "calibration": CALIBRATION,
            "pedal_map": asdict(pedals),
            "steps_per_window": STEPS,
        },
        "conditions": {
            "recording": key,
            "road": "German public roads",
            "grade": "unknown",
            "tires": "unknown",
            "payload": "unknown",
        },
        "units": {k: SI_UNITS[k] for k in FIELDS},
        "limits": LIMITS,
    }
    write_json(directory / "metadata.json", metadata)
    report = compare_measured_trace(
        directory / "reference.csv", directory / "actual.csv", metadata
    )
    report["peak_locations"] = {}
    for i, field in enumerate(FIELDS):
        error = run.predicted[:, :, i] - run.measured[:, :, i]
        w, j = map(int, np.unravel_index(np.argmax(np.abs(error)), error.shape))
        report["peak_locations"][field] = {
            "window": w + 1,
            "step": j + 1,
            "t": float(t[w * STEPS + j + 1]),
            "initial_vx": float(run.persistence[w, 0, 0]),
            "measured": float(run.measured[w, j, i]),
            "predicted": float(run.predicted[w, j, i]),
        }
    write_json(directory / "report.json", report)
    local_review(directory, key, t, controls, run, report["peak_locations"])
    return report


def stratify(pooled: Replay) -> dict:
    """Expose the influence of easy standstill samples without changing the gates."""
    start_speed = pooled.persistence[:, 0, 0]
    groups = {
        "below_0.5_mps": start_speed < 0.5,
        "at_least_0.5_mps": start_speed >= 0.5,
    }
    output = {}
    for name, mask in groups.items():
        if mask.any():
            subset = Replay(
                pooled.measured[mask], pooled.predicted[mask], pooled.persistence[mask]
            )
            data = summarize(subset)
            output[name] = {"windows": data["windows"], "metrics": data["metrics"]}
    return output


def experiment(cache: Path, output: Path, *, download: bool = False) -> dict:
    def read(key):
        return load_recording(cache, key, download=download)

    # Freeze calibration before loading either held-out recording.
    pedals = calibrate(align(read(CALIBRATION)))
    results = {}
    runs = []
    for key in TEST_RUNS:
        raw = read(key)
        drive = align(raw)
        controls = pedals.controls(drive)
        scored = replay(drive, controls)
        runs.append(scored)
        summary = summarize(scored)
        summary["speed_rows"] = len(raw["vehicle_speed"])
        summary["aligned_rows"] = len(drive.time_us)
        summary["unused_tail_intervals"] = len(drive.time_us) - 1 - summary["samples"]
        report = export_run(output / key, key, drive, controls, scored, pedals)
        for field, saved in report["results"].items():
            stat = summary["metrics"][field]
            if stat["passed"] != saved["passed"] or not np.allclose(
                [stat["rmse"], stat["max_abs_error"]],
                [saved["rmse"], saved["max_abs_error"]],
                rtol=1e-10,
                atol=1e-12,
            ):
                raise ValueError(
                    f"CSV comparison disagrees with in-memory metrics for {key}/{field}"
                )
        results[key] = summary
    pooled = Replay(
        *(
            np.concatenate([getattr(r, k) for r in runs])
            for k in ("measured", "predicted", "persistence")
        )
    )
    results["pooled"] = summarize(pooled)
    summary = {
        "source": "https://a2d2-dataset.github.io/",
        "archive_sha256": ARCHIVES,
        "calibration": CALIBRATION,
        "pedal_map": asdict(pedals),
        "steps_per_window": STEPS,
        "nominal_hz": HZ,
        "limits": LIMITS,
        "passed": all(results[k]["passed"] for k in TEST_RUNS),
        "results": results,
        "by_initial_speed": stratify(pooled),
    }
    write_json(output / "summary.json", summary)
    return summary


def verify(summary: object, expected: object, path: str = "summary"):
    """Numerical reproducibility is independent of meeting the error limits."""
    if isinstance(expected, dict):
        if not isinstance(summary, dict) or summary.keys() != expected.keys():
            raise ValueError(f"Changed report fields at {path}")
        for key, value in expected.items():
            verify(summary[key], value, f"{path}.{key}")
    elif isinstance(expected, list):
        if not isinstance(summary, list) or len(summary) != len(expected):
            raise ValueError(f"Changed report array at {path}")
        for index, item in enumerate(expected):
            verify(summary[index], item, f"{path}[{index}]")
    elif isinstance(expected, float):
        if not np.isclose(summary, expected, rtol=1e-6, atol=1e-8):
            raise ValueError(f"Changed value at {path}: {summary} vs {expected}")
    elif summary != expected:
        raise ValueError(f"Changed value at {path}: {summary} vs {expected}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cache", type=Path, default=Path("build/a2d2"))
    parser.add_argument("--output", type=Path, default=Path("build/road-test"))
    parser.add_argument(
        "--download",
        action="store_true",
        help="Fetch missing A2D2 bus archives (440 MB total)",
    )
    parser.add_argument(
        "--verify",
        action="store_true",
        help="Compare with the published aggregate report",
    )
    parser.add_argument(
        "--check",
        action="store_true",
        help="Return 1 if either drive misses a screening limit",
    )
    args = parser.parse_args()
    try:
        summary = experiment(args.cache, args.output, download=args.download)
        if args.verify:
            verify(summary, json.loads(PUBLISHED.read_text(encoding="utf8")))
            print("Reproduced the published aggregate results.")
    except (OSError, ValueError) as error:
        parser.error(str(error))
    for key, data in summary["results"].items():
        print(f"{key} ({data['windows']} windows, {data['samples']} samples)")
        for field, stat in data["metrics"].items():
            print(
                f"  {field:<10} RMSE {stat['rmse']:.4f}  peak {stat['max_abs_error']:.4f} {SI_UNITS[field]}"
            )
    print(
        "Both recordings meet the limits."
        if summary["passed"]
        else "Road test limits NOT MET."
    )
    print((args.output / "summary.json").resolve())
    return int(args.check and not summary["passed"])


if __name__ == "__main__":
    raise SystemExit(main())
