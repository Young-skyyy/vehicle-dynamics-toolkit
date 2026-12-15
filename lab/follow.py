"""Free rollout from initial conditions. Measurements after t=0 only score the model."""

import csv
import math
from itertools import groupby
from pathlib import Path

import numpy as np

from vehicle_dynamics_toolkit.vehicle import acc_simulation


def replay():
    with (Path(__file__).parent / "data/us101.csv").open() as f:
        for key, rows in groupby(
            csv.DictReader(f), lambda r: (r["start_ms"], r["ego"], r["lead"])
        ):
            t, lead, ego, gap = np.array(
                [
                    [float(r[k]) for k in ("t", "leader_mps", "ego_mps", "gap_m")]
                    for r in rows
                ]
            ).T
            if (
                len(t) != 101
                or not np.allclose(t, np.arange(101) / 10)
                or not np.isfinite([lead, ego, gap]).all()
            ):
                raise ValueError(key)
            sim = acc_simulation(list(zip(t, lead * 3.6)), ego[0] * 3.6, gap[0], dt=0.1)
            pred = np.array(sim["follower_kmh"]) / 3.6
            distance = np.array(sim["gap_m"])
            # Constant-speed ego with identical leader motion.
            baseline = (
                gap[0] + np.r_[0, np.cumsum(0.05 * (lead[1:] + lead[:-1]))] - ego[0] * t
            )
            trace = np.column_stack([t, lead, ego, pred, gap, distance, baseline])
            if not np.isfinite(trace).all():
                raise ValueError(key)
            yield "-".join(key), trace, sim["collision_s"]


def scores(trace):
    _, _, v, p, g, d, b = trace[1:].T
    result = {}
    for label, err in [
        ("speed", p - v),
        ("gap", d - g),
        ("constant_speed", trace[0, 2] - v),
        ("baseline_gap", b - g),
    ]:
        result[label] = [
            math.sqrt(np.mean(err**2)),
            float(np.mean(abs(err))),
            float(np.mean(err)),
        ]
    return result


def aggregate(runs):
    # Equal durations: pooled RMS is the quadratic mean of episode RMS values.
    individual = [scores(trace) for _, trace, _ in runs]
    result = {}
    for name in individual[0]:
        rms, mae, bias = np.array([r[name] for r in individual]).T
        result[name] = [
            float(np.sqrt(np.mean(rms**2))),
            float(mae.mean()),
            float(bias.mean()),
        ]
    return result


if __name__ == "__main__":
    runs = list(replay())
    print(
        len(runs), aggregate(runs), "collisions", sum(c is not None for _, _, c in runs)
    )
