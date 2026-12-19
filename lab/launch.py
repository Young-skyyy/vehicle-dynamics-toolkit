"""Calibration-only selection of a speed-dependent Q7 longitudinal input map."""

from dataclasses import dataclass
from itertools import product

import numpy as np

from vehicle_dynamics_toolkit.kinematics import _advance_speed
from vehicle_dynamics_toolkit.vehicle import (
    RHO_AIR,
    G,
    calc_acceleration,
    calc_wheel_force,
)

from .road_test import STEPS, q7_proxy, replay


@dataclass(frozen=True)
class Shape:
    creep_end: float
    gain_end: float
    lag: int

    def pedal(self, drive):
        return drive.pedal[np.maximum(0, np.arange(len(drive.pedal)) - self.lag)]

    def features(self, v, p, b):
        """Linear basis for effective wheel force per mass before road load."""
        creep = np.clip(1 - v / self.creep_end, 0, 1)
        slow = np.clip((self.gain_end - v) / (self.gain_end - 2), 0, 1)
        fast = np.clip((v - 2) / 4, 0, 1)
        brake = np.minimum(b / 2, 1)
        high = np.maximum(p - 0.2, 0)
        return np.stack(
            (
                creep * (1 - brake),
                (1 - creep) * (1 - brake),
                slow * p,
                (1 - slow) * p,
                slow * high,
                (1 - slow) * high,
                -b,
                -fast * brake,
                -np.maximum(v - 6, 0) * brake,
            ),
            axis=-1,
        )

    def fit(self, drive, span, train):
        """Fit accumulated velocity changes with every interval inside the training block."""
        car = q7_proxy()
        v = drive.observed[:, 0]
        dt = np.diff(drive.time_us) * 1e-6
        p = self.pedal(drive)
        b = np.maximum(drive.pressure_bar, 0)
        X = self.features(v, p, b)
        road = road_load(v, car)
        # With the brake engaged near zero, cancel rolling resistance only.
        # The pressure slope still opposes motion. Rest samples censor braking.
        target = np.diff(v) + dt * (road[:-1] - hold(v, b, car)[:-1])
        # Mask before prefix sums so excluded data cannot affect rounding.
        valid = train.copy()
        valid[: self.lag] = False
        if self.lag:
            valid[self.lag :] &= train[: -self.lag]
        valid &= v > 0.05

        def integrate(x):
            sums = np.cumsum(np.concatenate((np.zeros_like(x[:1]), x)), axis=0)
            return sums[span:] - sums[:-span]

        use = integrate(valid[:-1].astype(int)) == span
        # Include both endpoints and all delayed inputs in the split check.
        use &= train[span:] & (v[span:] > 0.05)
        X[~valid] = 0
        target[~valid[:-1]] = 0
        design = integrate(X[:-1] * dt[:, None])[use]
        y = integrate(target)[use]
        coef, _, rank, _ = np.linalg.lstsq(design, y, rcond=None)
        if rank != len(coef) or not np.isfinite(coef).all():
            raise ValueError("Insufficient excitation for launch fit")
        return coef


def road_load(v, car):
    return car.rolling_coeff * G + 0.5 * RHO_AIR * car.cd * car.area / car.mass * v**2


def hold(v, b, car):
    return car.rolling_coeff * G * np.minimum(b / 2, 1) * np.clip((6 - v) / 4, 0, 1)


def validation_errors(drive, shape, coef, starts):
    """Batch validation of requested force before enforcing drivetrain limits."""
    car = q7_proxy()
    p = shape.pedal(drive)
    b = np.maximum(drive.pressure_bar, 0)
    v = drive.observed[starts, 0].copy()
    dt = np.diff(drive.time_us) * 1e-6
    errors = []
    for j in range(STEPS):
        i = starts + j
        demand = shape.features(v, p[i], b[i]) @ coef + hold(v, b[i], car)
        v = np.maximum(0, v + dt[i] * (demand - road_load(v, car)))
        errors.append(v - drive.observed[i + 1, 0])
    return np.array(errors).T


def select(drive):
    """Four chronological blocks. Targets never cross a block boundary."""
    starts = np.arange(0, len(drive.observed) - STEPS, STEPS)
    folds = np.array_split(starts, 4)
    scores = []
    # One-second stride inside each validation block, never across a split.
    groups = [np.arange(f[0], f[-1] + 1, STEPS // 5) for f in folds]
    initial = drive.observed[np.concatenate(groups), 0]
    for c, h, lag, span in product(
        (4, 6, 8), (12, 16, 20), (10, 15, 20), (15, 50, 100)
    ):
        shape = Shape(c, h, lag)
        parts = []
        for fold in groups:
            train = np.ones(len(drive.time_us), dtype=bool)
            train[fold[0] : fold[-1] + STEPS + 1] = False
            coef = shape.fit(drive, span, train)
            parts.append(validation_errors(drive, shape, coef, fold))
        errors = np.concatenate(parts)
        low = errors[initial < 5]
        rest = errors[initial < 0.5]
        rest_rms = float(np.sqrt(np.mean(rest**2)))
        rest_peak = float(np.max(np.abs(rest)))
        rms = float(np.sqrt(np.mean(low**2)))
        peak = float(np.abs(low).max())
        scores.append(
            {
                "shape": shape,
                "span": span,
                "rmse": rms,
                "peak": peak,
                "rest_rmse": rest_rms,
                "rest_peak": rest_peak,
                "cost": (rms + rest_rms) / 0.3 + peak + rest_peak,
            }
        )
    best = min(scores, key=lambda x: x["cost"])
    shape = best["shape"]
    coef = shape.fit(drive, best["span"], np.ones(len(drive.time_us), dtype=bool))
    return best, coef, scores


def roll(drive, shape, coef):
    """Use predicted speed only after reset. Convert desired force to bounded inputs."""
    car = q7_proxy()
    p = shape.pedal(drive)
    b = np.maximum(drive.pressure_bar, 0)
    return replay_demand(
        drive, lambda i, v: shape.features(v, p[i], b[i]) @ coef + hold(v, b[i], car)
    )


def replay_demand(drive, request):
    car = q7_proxy()
    controls = np.zeros((len(drive.time_us), 3))
    controls[:, 2] = drive.steer_rad
    n = (len(controls) - 1) // STEPS * STEPS
    expected = np.empty(n)
    dt = np.diff(drive.time_us) * 1e-6
    for i in range(n):
        if i % STEPS == 0:
            v = float(drive.observed[i, 0])
        demand = float(request(i, v))
        full = calc_wheel_force(car, v)
        throttle = min(1, max(0, demand) * car.mass / full)
        brake = min(1, max(0, -demand) / (0.8 * G))
        controls[i, :2] = throttle, brake
        v, _ = _advance_speed(
            v, calc_acceleration(car, v, throttle, brake=brake), float(dt[i])
        )
        expected[i] = v
    run = replay(drive, controls)
    np.testing.assert_allclose(
        expected, run.predicted[:, :, 0].ravel(), rtol=0, atol=1e-8
    )
    return run
