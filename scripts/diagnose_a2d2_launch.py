"""Recheck run 2, window 113 from the existing road-test cache. No fitting or downloads."""

import argparse
import csv
import hashlib
import json
from dataclasses import replace
from itertools import islice
from pathlib import Path

import numpy as np

from lab.a2d2 import PUBLISHED, verify
from lab.a2d2_source import ARCHIVES, load_recording
from lab.road_test import (
    CALIBRATION,
    FIELDS,
    LIMITS,
    STEPS,
    Drive,
    PedalMap,
    align,
    q7_proxy,
    replay,
)
from vehicle_dynamics_toolkit.vehicle import calc_resistance, calc_wheel_force

KEY = "20190401145936"
WINDOW = 113
FIRST = (WINDOW - 1) * STEPS
BLOCK = slice(FIRST, FIRST + STEPS + 1)  # Initial state plus 250 interval ends.


def check_saved(directory, report, times, drive, controls, predictions):
    """Match the original inputs, measurements and predictions before any contrast."""

    def rows(name):
        with (directory / f"{name}.csv").open(encoding="utf8", newline="") as f:
            return list(islice(csv.DictReader(f), FIRST, FIRST + STEPS))

    inputs = rows("inputs")
    if len(inputs) != STEPS or any(int(r["window"]) != WINDOW for r in inputs):
        raise ValueError("Wrong input window")
    initial = [float(inputs[0][k]) for k in ("initial_vx", "initial_yaw_rate")]
    np.testing.assert_allclose(initial, drive.observed[0, :2], rtol=0, atol=1e-12)
    np.testing.assert_allclose(
        [
            [float(r[k]) for k in ("t", "dt", "throttle", "brake", "steer_rad")]
            for r in inputs
        ],
        np.column_stack((times[:-1], np.diff(times), controls[:-1])),
        rtol=0,
        atol=1e-10,
    )
    diffs = {}
    for name, values in (("reference", drive.observed[1:]), ("actual", predictions)):
        path = directory / f"{name}.csv"
        if hashlib.sha256(path.read_bytes()).hexdigest() != report[name + "_sha256"]:
            raise ValueError(f"Changed {name} trace")
        saved = np.array([[float(r[k]) for k in ("t", *FIELDS)] for r in rows(name)])
        regenerated = np.column_stack((times[1:], values))
        np.testing.assert_allclose(regenerated, saved, rtol=0, atol=1e-9)
        diffs[name] = float(np.max(np.abs(saved[:, 1] - values[:, 0])))
    return diffs


def speed_stats(t, measured, predicted):
    error = predicted - measured
    peak = int(np.argmax(np.abs(error)))
    positive = np.flatnonzero(predicted > 0)
    return {
        "first_positive_s": float(t[positive[0]]) if len(positive) else None,
        "peak_step": peak + 1,
        "peak_abs_mps": float(abs(error[peak])),
        "rmse_mps": float(np.sqrt(np.mean(error**2))),
        "max_speed_mps": float(predicted.max()),
        "end_speed_mps": float(predicted[-1]),
    }


def diagnose(cache, results, output):
    directory = results / KEY
    report = json.loads((directory / "report.json").read_text(encoding="utf8"))
    parent = json.loads(PUBLISHED.read_text(encoding="utf8"))
    config = report["provenance"]["configuration"]
    if (
        report["peak_locations"]["vx"]["window"] != WINDOW
        or report["provenance"]["archive_sha256"] != ARCHIVES[KEY]
        or config["calibration"] != CALIBRATION
        or report["provenance"]["limits"] != LIMITS
    ):
        raise ValueError("Different archive, peak window, pedal calibration or limits")
    verify(config["pedal_map"], parent["pedal_map"], "pedal_map")
    mapping = PedalMap(**config["pedal_map"])
    raw = load_recording(cache, KEY)
    full = align(raw)
    drive = Drive(
        full.time_us[BLOCK],
        full.observed[BLOCK],
        full.pedal[BLOCK],
        full.pressure_bar[BLOCK],
        full.steer_rad[BLOCK],
    )
    clock = drive.time_us
    times = (clock - full.time_us[0]) * 1e-6
    t = (clock - clock[0]) * 1e-6
    measured = drive.observed[1:, 0]

    # Compute the controls on the original clock before slicing. This preserves
    # the 15 pedal samples preceding the reset, including the very first command.
    base = mapping.controls(full)[BLOCK]
    baseline = replay(drive, base).predicted[0]
    diffs = check_saved(directory, report, times, drive, base, baseline)
    # The gate is a property of the original drive. Do not rescore a test
    # drive or apply its RMSE gate to this post-selected five-second sample.
    peak = report["peak_locations"]["vx"]
    np.testing.assert_allclose(
        [times[-1], measured[-1], baseline[-1, 0]],
        [peak["t"], peak["measured"], peak["predicted"]],
        rtol=0,
        atol=1e-9,
    )
    contrasts = {"baseline": baseline[:, 0]}
    for name, change, fixed in [
        ("no_constant_loss", {"lift_deceleration": 0.0}, [0, 2]),
        ("no_pedal_delay", {"lag_steps": 0}, [1, 2]),
    ]:
        controls = replace(mapping, **change).controls(full)[BLOCK]
        np.testing.assert_array_equal(controls[:, fixed], base[:, fixed])
        contrasts[name] = replay(drive, controls).predicted[0, :, 0]
    stats = {name: speed_stats(t[1:], measured, v) for name, v in contrasts.items()}
    for row in stats.values():
        for metric in ("peak_abs_mps", "rmse_mps"):
            row["reduction_" + metric] = stats["baseline"][metric] - row[metric]

    # Use original microsecond stamps. Raw pedal, held pedal, delayed throttle
    # and the next speed measurement have distinct timestamps.
    def first_raw_positive(name):
        stamps, values = raw[name].T
        hit = stamps[(stamps >= clock[0]) & (stamps <= clock[-1]) & (values > 0)]
        return float((hit[0] - clock[0]) * 1e-6) if len(hit) else None

    ages = {}
    for name, series in raw.items():
        stamps = series[:, 0]
        idx = np.searchsorted(stamps, clock, side="right") - 1
        ages[name] = int(np.max(clock - stamps[idx]))

    car = q7_proxy()
    unit_drive = calc_wheel_force(car, 0.0, 1.0) / car.mass
    rolling = calc_resistance(car, 0.0) / car.mass
    loss = mapping.lift_deceleration
    max_drive = unit_drive * base[:-1, 0].max()
    threshold_pct = 100 * (rolling + loss) / (unit_drive * mapping.throttle_gain)
    evidence = {
        "recording": KEY,
        "window": WINDOW,
        "archive_sha256": ARCHIVES[KEY],
        "original_recording_passed": report["passed"],
        "original_speed_limits": LIMITS["vx"],
        "pedal_map": config["pedal_map"],
        "calibration": CALIBRATION,
        "start_end_us": [int(clock[0]), int(clock[-1])],
        "start_end_s": [float(times[0]), float(times[-1])],
        "steps": STEPS,
        "dt_range_us": [int(np.diff(clock).min()), int(np.diff(clock).max())],
        "max_age_us": ages,
        "max_abs_reproduction_error_mps": diffs,
        "initial_vx_mps": float(drive.observed[0, 0]),
        "initial_yaw_rad_s": float(drive.observed[0, 1]),
        "initial_vy_mps": float(car.cg_to_rear * drive.observed[0, 1]),
        "first_raw_speed_s": first_raw_positive("vehicle_speed"),
        "first_raw_pedal_s": first_raw_positive("accelerator_pedal"),
        "first_held_pedal_s": float(t[np.flatnonzero(drive.pedal > 0)[0]]),
        "first_effective_throttle_s": float(t[np.flatnonzero(base[:, 0] > 0)[0]]),
        "pressure_range_bar": [
            float(drive.pressure_bar[:-1].min()),
            float(drive.pressure_bar[:-1].max()),
        ],
        "baseline_brake_range": [float(base[:-1, 1].min()), float(base[:-1, 1].max())],
        "max_pedal_pct": float(100 * drive.pedal[:-1].max()),
        "standstill": {
            "full_throttle_mps2": unit_drive,
            "drive_at_peak_pedal_mps2": float(max_drive),
            "rolling_mps2": rolling,
            "constant_loss_mps2": loss,
            "margin_mps2": float(max_drive - rolling - loss),
            "zero_pressure_pedal_threshold_pct": threshold_pct,
        },
        "measured_end_mps": float(measured[-1]),
        "speed": stats,
    }
    output.mkdir(parents=True, exist_ok=True)
    with (output / "window-113.csv").open("w", encoding="utf8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "start_s",
                "end_s",
                "pedal_pct",
                "pressure_bar",
                "throttle",
                "brake",
                "steer_rad",
                "measured_mps",
                *(k + "_mps" for k in contrasts),
            ]
        )
        writer.writerows(
            np.column_stack(
                (
                    t[:-1],
                    t[1:],
                    drive.pedal[:-1] * 100,
                    drive.pressure_bar[:-1],
                    base[:-1],
                    measured,
                    *contrasts.values(),
                )
            )
        )
    (output / "diagnosis.json").write_text(
        json.dumps(evidence, indent=2, allow_nan=False) + "\n", encoding="utf8"
    )
    return evidence


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cache", type=Path, default=Path("build/a2d2"))
    parser.add_argument("--results", type=Path, default=Path("build/road-test"))
    parser.add_argument("--output", type=Path, default=Path("build/launch-113"))
    args = parser.parse_args()
    print(json.dumps(diagnose(args.cache, args.results, args.output), indent=2))
