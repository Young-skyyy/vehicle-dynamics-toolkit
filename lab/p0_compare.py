"""Supplementary comparator chosen after seeing first scores. Does not change the lock."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from .a2d2_source import load_recording
from .p0 import FROZEN, HASHES, check_lock, merge_frames, sparse, valid_origins
from .road_test import HZ, STEPS, TEST_RUNS, align


def constant_ax(d, origins, steps):
    i = np.asarray(origins, dtype=int)
    dt = (d.time_us[i + steps] - d.time_us[i]) * 1e-6
    return (
        np.maximum(0, d.observed[i, 0] + dt * d.observed[i, 2])
        - d.observed[i + steps, 0]
    )


def compare(cache, semantic):
    check_lock()
    scores = {}
    for key in HASHES:
        raw = (semantic / (key + ".json")).read_bytes()
        if hashlib.sha256(raw).hexdigest() != HASHES[key]:
            raise ValueError("Changed input")
        d = sparse(merge_frames(json.loads(raw)))
        idx = valid_origins(d, FROZEN.controls(d), 5)
        scores[key] = {5: constant_ax(d, idx, 5)}
    for key in TEST_RUNS:
        d = align(load_recording(cache, key))
        idx = np.arange(0, len(d.time_us) - STEPS, HZ)
        scores[key] = {h: constant_ax(d, idx, h) for h in (HZ, 3 * HZ, STEPS)}
    return {
        k: {
            h: {
                "windows": len(e),
                "speed_rmse": float(np.sqrt(np.mean(e**2))) if len(e) else None,
            }
            for h, e in v.items()
        }
        for k, v in scores.items()
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--cache", type=Path, required=True)
    p.add_argument("--semantic", type=Path, required=True)
    args = p.parse_args()
    print(json.dumps(compare(args.cache, args.semantic), indent=2, allow_nan=False))
