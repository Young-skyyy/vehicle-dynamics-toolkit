"""Offline sensitivity checks on previously inspected drives. No model selection."""

import argparse
from pathlib import Path

import numpy as np

from lab.a2d2_source import load_recording
from lab.diagnostics import cluster, diagnose, features
from lab.road_test import STEPS, TEST_RUNS, align


def audit(cache):
    summary, rows = diagnose(cache)
    ordered = sorted(rows, key=lambda r: (r["drive"], r["window"]))
    flags = np.array(
        [any(s["peak_flag"] for s in r["signals"].values()) for r in ordered]
    )
    blocks = []
    for key in TEST_RUNS:
        raw = load_recording(cache, key)
        d = align(raw)
        blocks.append(features(d, (len(d.time_us) - 1) // STEPS))
        if key == TEST_RUNS[1]:
            for w in (48, 113):
                start = (w - 1) * STEPS
                t = d.time_us[start : start + STEPS + 1]
                ages = []
                for signal in raw.values():
                    clock = signal[:, 0]
                    ages.extend(t - clock[np.searchsorted(clock, t, side="right") - 1])
                item = next(
                    r for r in ordered if r["drive"] == key and r["window"] == w
                )
                print(
                    "window, duration s, maximum sample age ms",
                    w,
                    (t[-1] - t[0]) / 1e6,
                    max(ages) / 1000,
                )
                for f in ("vx", "yaw_rate"):
                    s = item["signals"][f]
                    print(
                        f,
                        "step",
                        s["peak_step"],
                        "signed error",
                        s["signed_peak"],
                        "elapsed s",
                        (t[s["peak_step"]] - t[0]) / 1e6,
                    )
                print(
                    "conditional yaw",
                    item["signals"]["yaw_rate"]["measured_speed_diagnostic"],
                )
    print(
        "remaining conditional yaw violations", summary["yaw_peak_with_measured_speed"]
    )
    print("review without peak", summary["all"]["any_review"] - sum(flags))
    matrix = np.vstack(blocks)
    base = cluster(matrix)
    upper = np.triu_indices(len(base), 1)
    same = (base[:, None] == base)[upper]
    for k in (4, 5, 6, 7, 8):
        coverage, changes = [], []
        for seed in range(10):
            labels = cluster(matrix, k, seed=seed)
            coverage.append(sum(sorted(np.bincount(labels[flags]))[-2:]))
            changes.append(np.mean((labels[:, None] == labels)[upper] != same))
        print(
            "k, top-two peak coverage, pair disagreement range",
            k,
            min(coverage),
            max(coverage),
            round(min(changes), 4),
            round(max(changes), 4),
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--cache", type=Path, default=Path("build/a2d2"))
    audit(parser.parse_args().cache)
