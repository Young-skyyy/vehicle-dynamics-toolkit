"""Post-score checks. Reproduce the frozen experiment, then inspect moving starts."""

import argparse
import json
from pathlib import Path

import numpy as np

from lab import blind5 as b
from lab.a2d2 import verify


def inspect(cache, report):
    keys = b.validate(cache)
    verify(report["lock_sha256"], b.digest(b.LOCK))
    moving = []
    pairs = []
    groups = {"Q3": [], "A3": []}
    for k in keys:
        bus = b.read_bus(cache / (k + ".zst"))
        selection, records = b.evaluate(bus)
        verify({"selection": selection, **b.summary(records)}, report["logs"][k])
        if not records:
            continue
        groups[k[:2]].extend(records)
        d, ok, fwd = b.decode(bus)
        keep = []
        for i in range(b.HISTORY, len(ok) - b.STEPS, b.STEPS):
            region = slice(i - b.HISTORY, i + b.STEPS + 1)
            if ok[region].all() and fwd[region].all():
                keep.append(d.observed[i, 0] >= 1)
        moving.extend(r for r, take in zip(records, keep, strict=True) if take)
        score = report["logs"][k]["endpoints"]["5"]
        pairs.append(
            [
                score["vx"]["rmse"],
                score["vx"]["hold_rmse"],
                score["ca_speed_rmse"],
                score["linear_speed_rmse"],
            ]
        )
    verify(b.summary(groups["Q3"] + groups["A3"]), report["pooled"])
    for group, records in groups.items():
        verify(b.summary(records), report["models"][group])
    pairs = np.asarray(pairs)
    rng = np.random.default_rng(42)
    sampled = pairs[rng.integers(len(pairs), size=(10000, len(pairs)))]
    draws = np.sqrt(np.mean(sampled**2, axis=1))
    return {
        "moving_start_ge_1": b.summary(moving),
        "paired_device_bootstrap": {
            name: {
                "wins": int(sum(pairs[:, 0] < pairs[:, j])),
                "interval": np.quantile(
                    draws[:, 0] - draws[:, j], [0.025, 0.975]
                ).tolist(),
            }
            for j, name in enumerate(["hold", "constant_ax", "linear"], 1)
        },
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--cache", type=Path, required=True)
    p.add_argument("--report", type=Path, required=True)
    args = p.parse_args()
    print(
        json.dumps(inspect(args.cache, json.loads(args.report.read_bytes())), indent=2)
    )
