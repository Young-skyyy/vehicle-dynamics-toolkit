"""Separate release from rest and the loss of rolling creep under braking."""

import json
from dataclasses import asdict, dataclass, replace
from itertools import product

import numpy as np

from .a2d2 import write_json
from .creep import BASE, RESPONSE, Coupling, design_matrix, eligible, estimate, residual
from .creep_study import FROZEN
from .launch_response import fit, read_drive, rolling_sum, simulate
from .launch_study import score
from .road_test import CALIBRATION, STEPS

PARENT = json.loads(FROZEN.read_text())
MAP = Coupling(**PARENT["shape"])


@dataclass(frozen=True)
class Rule:
    stop_speed: float
    stop_bar: float
    retained: float
    wait: int
    firm: float = 0
    disconnect: bool = False


def release_age(b, threshold=2):
    """Consecutive samples below the pressure threshold. Assume released before the log starts."""
    i = np.arange(len(b))
    return i - np.maximum.accumulate(np.where(b >= threshold, i, -1000))


class Transition:
    def __init__(self, inputs, rule):
        self.inputs = inputs
        self.rule = rule
        self.age = release_age(inputs.base.pressure)
        self.gentle = release_age(inputs.base.pressure, rule.firm) > MAP.memory
        self.rolling = None

    def request(self, i, v, coef):
        u = self.inputs.base
        r = self.rule
        b = u.pressure[i]
        # Resets have no previous simulated motion state. Initialize from speed.
        if self.rolling is None:
            self.rolling = v >= 0.5
        stop = (v <= r.stop_speed) & (b >= r.stop_bar)
        self.rolling = (v >= 0.5) | (self.rolling & ~stop & (v > 0))
        nominal = self.inputs.request(i, v, coef)
        # Latch a floor on the rolling factor only. Pressure, pedal and the
        # speed fade above 3 m/s still limit the retained torque.
        floor = MAP.roll_speed * r.retained
        extra = coef[..., -1] * (
            self.inputs.basis(i, np.maximum(v, floor)) - self.inputs.basis(i, v)
        )
        self.extra = np.where(self.rolling & self.gentle[i], extra, 0)
        # Once the rolling latch drops, remove the retained wheel torque until
        # rolling has been established again. The base pedal map stays active.
        if r.disconnect:
            self.extra = np.where(
                self.rolling, self.extra, -coef[..., -1] * self.inputs.basis(i, v)
            )
        # Hold a stationary vehicle during brake release, never re-lock a
        # moving one. A delayed pedal command permits explicit departure.
        self.locked = (
            (v == 0) & (self.age[i] <= r.wait) & (u.pedal[i] == 0) & (r.wait > 0)
        )
        return np.where(self.locked, np.minimum(nominal, 0), nominal + self.extra)


def events(y, pred, t, start):
    """Score the first transition in each eligible window, including misses."""
    result = {}
    for name, mask, observed, modeled in (
        ("launch", start == 0, y >= 0.1, pred >= 0.1),
        ("stop", start >= 0.5, y <= 0.05, pred <= 0.05),
    ):
        seen = observed.any(axis=1) & mask
        reached = modeled.any(axis=1) & mask
        both = seen & reached
        j = np.arange(len(t))
        dt = t[j, modeled.argmax(axis=1)] - t[j, observed.argmax(axis=1)]
        result[name] = {
            "events": int(seen.sum()),
            "matched": int(both.sum()),
            "missed": int((seen & ~reached).sum()),
            "false": int((reached & ~seen).sum()),
            "mae_s": float(np.abs(dt[both]).mean()) if both.any() else None,
            "loss_s": float(
                (np.abs(dt[both]).sum() + t[seen ^ reached, -1].sum())
                / max(1, seen.sum())
            ),
        }
    return result


def train(cache, out):
    d, a = read_drive(cache, CALIBRATION)
    u = RESPONSE.inputs(d, a)
    x = MAP.prepare(u)
    v = d.observed[:, 0]
    groups = [
        np.arange(block[0], block[-1] + 1, 50)
        for block in np.array_split(np.arange(0, len(v) - STEPS, STEPS), 4)
    ]
    idx = np.concatenate(groups)
    base_design = u.design(d, BASE["span"])
    X = design_matrix(d, x)
    weights = []
    for g in groups:
        mask = np.ones(len(v), bool)
        mask[g[0] : g[-1] + STEPS + 1] = False
        c = fit(d, base_design, mask, RESPONSE.history, BASE["span"])
        usable = eligible(d, mask, max(MAP.memory - 1, RESPONSE.history))
        gain = estimate(X, residual(d, u, c), usable)
        weights.append(np.tile(np.r_[c, gain], (len(g), 1)))
    weights = np.vstack(weights)
    initial = v[idx]
    grid = idx[:, None] + np.arange(1, STEPS + 1)
    measured = v[grid]
    t = (d.time_us[grid] - d.time_us[idx, None]) * 1e-6
    light = (u.pressure >= 2) & (u.pressure < 5) & (d.pedal == 0)
    low = initial < 5
    masks = {
        "low": low,
        "light": low & (rolling_sum(light.astype(int), STEPS)[idx] >= 20),
        "rest": initial < 0.5,
        "faster": ~low,
    }

    def assess(rule):
        e = simulate(d, Transition(x, rule), idx, weights)
        stats = {k: score(e[m]) for k, m in masks.items()}
        times = events(measured[low], (measured + e)[low], t[low], initial[low])
        cost = sum(
            stats[k]["peak_mps"] + stats[k]["rmse_mps"] / 0.3
            for k in ("low", "light", "rest")
        ) + sum(m["loss_s"] for m in times.values())
        return {"rule": asdict(rule), "metrics": stats, "events": times, "cost": cost}

    ref = assess(Rule(0.1, 4, 0, 0))
    candidates = []
    for speed, bar, floor, firm, disconnect in product(
        (0.05, 0.2, 0.35), (3, 5, 7), (0.5, 0.75, 1), (5, 7, 10), (False, True)
    ):
        trial = assess(Rule(speed, bar, floor, 0, firm, disconnect))
        trial["allowed"] = all(
            trial["metrics"]["faster"][k] <= ref["metrics"]["faster"][k]
            for k in ("peak_mps", "rmse_mps")
        )
        candidates.append(trial)
    out.mkdir(parents=True, exist_ok=True)
    write_json(out / "selection.json", {"reference": ref, "candidates": candidates})
    admitted = [r for r in candidates if r["allowed"]]
    print("admitted", len(admitted))
    if not admitted:
        raise ValueError("No transition passes faster calibration limits")
    winner = min(admitted, key=lambda r: r["cost"])
    rolling = Rule(**winner["rule"])

    launches = [assess(replace(rolling, wait=w)) for w in (0, 5, 10, 15, 20, 25)]
    for trial in launches:
        trial["allowed"] = all(
            trial["metrics"]["faster"][k] <= ref["metrics"]["faster"][k]
            for k in ("peak_mps", "rmse_mps")
        )
    write_json(out / "launches.json", launches)
    winner = min((r for r in launches if r["allowed"]), key=lambda r: r["cost"])
    for r in [ref, winner]:
        print(
            r["rule"],
            r["cost"],
            r["events"],
            [
                (k, round(z["peak_mps"], 4), round(z["rmse_mps"], 4))
                for k, z in r["metrics"].items()
            ],
        )
    write_json(out / "frozen.json", {"parent": PARENT, "rule": winner["rule"]})
