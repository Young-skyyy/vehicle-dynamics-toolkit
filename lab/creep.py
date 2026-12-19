"""Identify rolling creep retained under light braking on the calibration drive."""

import json
from dataclasses import asdict, dataclass
from itertools import product

import numpy as np

from .a2d2 import write_json
from .launch import road_load
from .launch_response import (
    CAR,
    Inputs,
    Response,
    fit,
    read_drive,
    rolling_sum,
    simulate,
    smooth,
)
from .launch_study import score
from .response_study import FROZEN
from .road_test import CALIBRATION, STEPS

BASE = json.loads(FROZEN.read_text())
RESPONSE = Response(**BASE["response"])
SPAN = 20


@dataclass(frozen=True)
class Coupling:
    cutoff: float
    roll_speed: float
    memory: int
    release: int = 0

    def basis(self, v, b, p, history):
        """Dimensionless corrections. All vanish by 5 m/s."""
        low = np.clip((5 - v) / 2, 0, 1)
        rolling = np.clip(v / self.roll_speed, 0, 1)
        lift = np.clip(1 - p / 0.1, 0, 1)
        pressed = np.minimum(b / 2, 1)
        light = pressed * np.clip((self.cutoff - b) / (self.cutoff - 2), 0, 1)
        # Retained drive requires rolling. A firm brake cannot create creep.
        retained = low * rolling * light * lift
        # A recent hard stop suppresses retained torque during release.
        return retained * np.clip((self.cutoff - history) / (self.cutoff - 2), 0, 1)

    def prepare(self, u):
        # Penalize only recent releases near rest. Use pressure history, never measured motion.
        i = np.arange(len(u.pressure))
        last = np.maximum.accumulate(np.where(u.pressure >= 2, i, -self.release - 1))
        pending = (
            np.clip((self.release - (i - last - 1)) / max(1, self.release), 0, 1)
            if self.release
            else np.zeros_like(i)
        )
        return Coupled(u, self, smooth(u.pressure, self.memory), pending)


@dataclass
class Coupled:
    base: Inputs
    shape: Coupling
    history: np.ndarray
    pending: np.ndarray

    def basis(self, i, v):
        return self.shape.basis(
            v, self.base.pressure[i], self.base.pedal[i], self.history[i]
        )

    def request(self, i, v, coef):
        nominal = self.base.request(i, v, coef[..., :-1])
        # Only reduce the creep part of the base request, never the pedal term.
        b = self.base.pressure[i]
        reduction = (
            self.pending[i]
            * np.clip(1 - v / 0.5, 0, 1)
            * np.maximum(1 - b / 2, 0)
            * self.base.ready[i]
            * np.maximum(1 - v / 6, 0)
            * coef[..., 0]
        )
        return nominal + self.basis(i, v) * coef[..., -1] - reduction


def eligible(d, mask, history):
    # Every endpoint and all command history must come from training.
    v = d.observed[:, 0]
    ok = rolling_sum(((v > 0.05) & (v < 5)).astype(int), SPAN + 1) == SPAN + 1
    ok[:history] = False
    ok[history:] &= (
        rolling_sum(mask.astype(int), history + SPAN + 1) == history + SPAN + 1
    )
    return ok


def residual(d, u, coef):
    v = d.observed[:, 0]
    dt = np.diff(d.time_us) * 1e-6
    ax = u.request(slice(None), v, coef) - road_load(v, CAR)
    return rolling_sum(np.diff(v) - dt * ax[:-1], SPAN)


def estimate(design, y, mask):
    # Ridge on integrated speed change. Enforce nonnegative retained torque.
    x = design[mask]
    if len(x) == 0 or not x.any():
        raise ValueError("No rolling brake excitation")
    return max(0.0, float(x @ y[mask] / (x @ x + 1)))


def design_matrix(d, coupled):
    dt = np.diff(d.time_us) * 1e-6
    basis = coupled.basis(slice(None), d.observed[:, 0])
    return rolling_sum(basis[:-1] * dt, SPAN)


def calibration_probe(d, u, base):
    v = d.observed[:, 0]
    dt = np.diff(d.time_us) * 1e-6
    valid = (v > 0) & (v < 3) & (d.pedal == 0) & (u.pressure >= 2) & (u.pressure < 5)
    mask = (rolling_sum(valid.astype(int), SPAN)[:-1] == SPAN) & (v[SPAN:] > 0)
    duration = rolling_sum(dt, SPAN)[mask]
    change = (v[SPAN:] - v[:-SPAN])[mask]
    return {
        "overlapping_intervals": int(mask.sum()),
        "measured_mps2": float(np.mean(change / duration)),
        "response_mps2": float(
            np.mean((change - residual(d, u, base)[mask]) / duration)
        ),
    }


def train(cache, out):
    d, angle = read_drive(cache, CALIBRATION)
    v = d.observed[:, 0]
    u = RESPONSE.inputs(d, angle)
    starts = np.arange(0, len(v) - STEPS, STEPS)
    groups = [np.arange(f[0], f[-1] + 1, 50) for f in np.array_split(starts, 4)]
    idx = np.concatenate(groups)
    masks = []
    coefs = []
    residuals = []
    original = u.design(d, BASE["span"])
    for g in groups:
        train_mask = np.ones(len(v), bool)
        train_mask[g[0] : g[-1] + STEPS + 1] = False
        masks.append(train_mask)
        coef = fit(d, original, train_mask, RESPONSE.history, BASE["span"])
        coefs.append(coef)
        residuals.append(residual(d, u, coef))

    light = (u.pressure >= 2) & (u.pressure < 5) & (d.pedal == 0)
    subsets = {
        "low": v[idx] < 5,
        "rest": v[idx] < 0.5,
        "faster": v[idx] >= 5,
        "light": (v[idx] < 5) & (rolling_sum(light.astype(int), STEPS)[idx] >= 20),
    }

    def metrics(model, weights):
        w = np.repeat(weights, [len(g) for g in groups], axis=0)
        e = simulate(d, model, idx, w)
        return {k: score(e[m]) for k, m in subsets.items()}

    ref = metrics(u, coefs)

    def evaluate_shape(shape):
        coupled = shape.prepare(u)
        X = design_matrix(d, coupled)
        history = max(RESPONSE.history, shape.memory - 1)
        weights = [
            np.r_[c, estimate(X, y, eligible(d, m, history))]
            for m, c, y in zip(masks, coefs, residuals, strict=True)
        ]
        stats = metrics(coupled, weights)
        allowed = all(
            stats["faster"][k] <= ref["faster"][k] for k in ("peak_mps", "rmse_mps")
        )
        cost = sum(
            stats[k]["peak_mps"] + stats[k]["rmse_mps"] / 0.3
            for k in ("low", "rest", "light")
        )
        return {
            "shape": asdict(shape),
            "stats": stats,
            "allowed": allowed,
            "cost": cost,
        }

    candidates = [
        evaluate_shape(Coupling(*args))
        for args in product((5, 6, 8, 10, 12), (0.2, 0.5, 1, 2), (1, 15, 35, 60, 100))
    ]
    out.mkdir(parents=True, exist_ok=True)
    base = np.array(BASE["coefficients"])
    probe = calibration_probe(d, u, base)
    write_json(
        out / "selection.json",
        {"reference": ref, "candidates": candidates, "probe": probe},
    )
    admissible = [r for r in candidates if r["allowed"]]
    print(probe, "admitted", len(admissible))
    if not admissible:
        raise ValueError("Faster-speed calibration regression")
    winner = min(admissible, key=lambda r: r["cost"])
    shape = Coupling(**winner["shape"])
    mask = eligible(d, np.ones(len(v), bool), max(RESPONSE.history, shape.memory - 1))
    c = estimate(design_matrix(d, shape.prepare(u)), residual(d, u, base), mask)
    recovery = [winner] + [
        evaluate_shape(Coupling(shape.cutoff, shape.roll_speed, shape.memory, release))
        for release in (10, 20, 30, 40, 50)
    ]
    print([(r["shape"]["release"], round(r["cost"], 4)) for r in recovery])
    winner = min((r for r in recovery if r["allowed"]), key=lambda r: r["cost"])
    shape = Coupling(**winner["shape"])
    write_json(out / "recovery.json", recovery)
    model = {"base": BASE, "shape": asdict(shape), "gain": c}
    write_json(out / "frozen.json", model)
    print(shape, c)
    for key, r in ref.items():
        print(
            key,
            [
                (round(r[k], 4), round(winner["stats"][key][k], 4))
                for k in ("peak_mps", "rmse_mps")
            ],
        )
