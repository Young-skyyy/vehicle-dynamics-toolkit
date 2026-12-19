"""Causal Q7 brake release, pedal response and body pitch sensitivity."""

import json
from dataclasses import asdict, dataclass
from itertools import product
from pathlib import Path

import numpy as np

from .a2d2 import PUBLISHED, write_json
from .a2d2_source import ARCHIVES, load_recording
from .launch import Shape, hold, road_load, validation_errors
from .launch_study import score
from .road_test import CALIBRATION, STEPS, PedalMap, align, q7_proxy, replay

PREVIOUS = Path(__file__).parent / "data/launch-map.json"
CAR = q7_proxy()


def read_drive(cache, key):
    signals = load_recording(cache, key, include_pitch=True)
    clock, angle = signals.pop("pitch_angle").T
    drive = align(signals)
    indices = clock.searchsorted(drive.time_us, side="right") - 1
    if indices.min() < 0 or np.max(drive.time_us - clock[indices]) > 15000:
        raise ValueError("Missing or stale pitch")
    return drive, np.deg2rad(angle[indices])


def smooth(x, width):
    return np.convolve(
        np.pad(x, (width - 1, 0), mode="edge"), np.ones(width) / width, "valid"
    )


@dataclass(frozen=True)
class Response:
    rise: int
    delay: int
    width: int
    brake_width: int
    pitch: bool
    direct: bool

    @property
    def history(self):
        return max(self.delay + self.width - 1, self.rise, self.brake_width - 1)

    def inputs(self, d, angle):
        i = np.arange(len(d.pedal))
        p = smooth(d.pedal, self.width)[np.maximum(0, i - self.delay)]
        b = np.maximum(d.pressure_bar, 0)
        # A new pressure application cancels any pending launch.
        last = np.maximum.accumulate(np.where(b >= 2, i, -self.rise - 1))
        ready = (
            np.clip((i - last - 1) / self.rise, 0, 1) if self.rise else np.ones_like(p)
        )
        return Inputs(
            p,
            b,
            ready,
            smooth(b, self.brake_width),
            self.direct,
            np.sin(angle) if self.pitch else None,
        )


@dataclass
class Inputs:
    pedal: np.ndarray
    pressure: np.ndarray
    ready: np.ndarray
    filtered: np.ndarray
    direct: bool
    pitch: np.ndarray | None

    def basis(self, i, v):
        p, b = self.pedal[i], self.pressure[i]
        X = Shape(6, 20, 0).features(v, p, b)
        X[..., 0] *= self.ready[i]
        if not self.direct:
            X[..., 6] = -self.filtered[i]
        memory = np.minimum(self.filtered[i] / 2, 1)
        X[..., 7] = -np.clip((v - 2) / 4, 0, 1) * memory
        X[..., 8] = -np.maximum(v - 6, 0) * memory
        # Allow a distinct slope above 30% pedal.
        extra = [np.maximum(p - 0.30, 0)]
        if self.pitch is not None:
            extra.append(self.pitch[i])
        return np.concatenate((X, np.stack(extra, axis=-1)), axis=-1)

    def request(self, i, v, coef):
        return (self.basis(i, v) * coef).sum(axis=-1) + hold(v, self.pressure[i], CAR)

    def design(self, d, span):
        v = d.observed[:, 0]
        dt = np.diff(d.time_us) * 1e-6
        x = self.basis(slice(None), v)[:-1] * dt[:, None]
        y = np.diff(v) + dt * (road_load(v, CAR) - hold(v, self.pressure, CAR))[:-1]
        return rolling_sum(x, span), rolling_sum(y, span)


def rolling_sum(x, n):
    total = np.cumsum(np.concatenate((np.zeros_like(x[:1]), x)), axis=0)
    return total[n:] - total[:-n]


def fit(d, design, train, history, span):
    x, y = design
    valid = rolling_sum(train.astype(int), history + span + 1) == history + span + 1
    moving = rolling_sum((d.observed[:, 0] > 0.05).astype(int), span + 1) == span + 1
    mask = moving.copy()
    mask[:history] = False
    mask[history:] &= valid
    A, target = x[mask], y[mask]
    if x.shape[1] == 11:
        # Weak gravity prior for the pitch term. Body pitch includes suspension motion.
        A = np.vstack([A, np.eye(11)[-1] * 2])
        target = np.append(target, 2 * 9.8)
    coef, _, rank, _ = np.linalg.lstsq(A, target, rcond=None)
    if rank != len(coef) or not np.isfinite(coef).all():
        raise ValueError("Insufficient response excitation")
    return coef


def simulate(d, u, starts, weights):
    v = d.observed[starts, 0].copy()
    dt = np.diff(d.time_us) * 1e-6
    errors = []
    for j in range(STEPS):
        i = starts + j
        v = np.maximum(0, v + dt[i] * (u.request(i, v, weights) - road_load(v, CAR)))
        errors.append(v - d.observed[i + 1, 0])
    return np.array(errors).T


def calibrate(cache, out):
    d, angle = read_drive(cache, CALIBRATION)
    v = d.observed[:, 0]
    starts = np.arange(0, len(v) - STEPS, STEPS)
    groups = [np.arange(f[0], f[-1] + 1, 50) for f in np.array_split(starts, 4)]
    idx = np.concatenate(groups)
    masks = []
    for g in groups:
        train = np.ones(len(v), dtype=bool)
        train[g[0] : g[-1] + STEPS + 1] = False
        masks.append(train)

    def metrics(errors):
        return {
            k: score(errors[m])
            for k, m in {
                "low": v[idx] < 5,
                "rest": v[idx] < 0.5,
                "faster": v[idx] >= 5,
            }.items()
        }

    previous = json.loads(PREVIOUS.read_text())
    old = Shape(**previous["shape"])
    ref = metrics(
        np.concatenate(
            [
                validation_errors(d, old, old.fit(d, previous["span"], m), g)
                for m, g in zip(masks, groups, strict=True)
            ]
        )
    )
    original = PedalMap(**json.loads(PUBLISHED.read_text())["pedal_map"])
    run = replay(d, original.controls(d))
    original_fast = score((run.predicted - run.measured)[v[starts] >= 5, :, 0])
    rows = []
    for rise, (delay, width), brake_width, pitch, direct in product(
        (0, 20, 40, 60),
        ((20, 1), (10, 21), (5, 31), (10, 31)),
        (1, 11, 21, 31),
        (False, True),
        (False, True),
    ):
        if direct and brake_width == 1:
            continue
        response = Response(rise, delay, width, brake_width, pitch, direct)
        u = response.inputs(d, angle)
        span = 50
        design = u.design(d, span)
        weights = np.vstack(
            [
                np.tile(fit(d, design, m, response.history, span), (len(g), 1))
                for m, g in zip(masks, groups, strict=True)
            ]
        )
        e = simulate(d, u, idx, weights)
        stats = metrics(e)
        fixed = score(e[(idx % STEPS == 0) & (v[idx] >= 5)])
        allowed = all(
            stats["faster"][k] <= ref["faster"][k] and fixed[k] <= original_fast[k]
            for k in ("rmse_mps", "peak_mps")
        )
        cost = sum(s["rmse_mps"] / 0.3 + s["peak_mps"] for s in stats.values())
        rows.append(
            {
                "response": asdict(response),
                "metrics": stats,
                "fast_fixed": fixed,
                "allowed": allowed,
                "cost": cost,
            }
        )
    out.mkdir(parents=True, exist_ok=True)
    write_json(
        out / "selection.json",
        {"previous": ref, "original_fast": original_fast, "rows": rows},
    )
    best = min((r for r in rows if r["allowed"]), key=lambda r: r["cost"], default=None)
    print(
        "fast reference",
        original_fast,
        ref["faster"],
        "admitted",
        sum(r["allowed"] for r in rows),
    )
    if best is None:
        raise ValueError("No candidate clears faster-speed constraints")
    response = Response(**best["response"])
    u = response.inputs(d, angle)
    coef = fit(d, u.design(d, span), np.ones(len(v), bool), response.history, span)
    model = {
        "recording": CALIBRATION,
        "sha256": ARCHIVES[CALIBRATION],
        "response": asdict(response),
        "span": span,
        "coefficients": coef.tolist(),
    }
    write_json(out / "frozen.json", model)
    print(best, model)
