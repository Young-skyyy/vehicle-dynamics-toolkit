"""Short-horizon open-loop tests of the Python plant on Audi A2D2 bus data."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from vehicle_dynamics_toolkit.simulation import DynamicsModel
from vehicle_dynamics_toolkit.vehicle import (
    G,
    Vehicle,
    calc_resistance,
    calc_wheel_force,
)

CALIBRATION = "20180810150607"
TEST_RUNS = ("20190401121727", "20190401145936")
STEPS = 250
HZ = 50
STEERING_RATIO = 15.8
# Project screening criteria in SI, frozen before scoring the two test drives.
LIMITS = {
    "vx": {"rmse": 1.0, "max_abs_error": 3.0},
    "yaw_rate": {"rmse": 0.05, "max_abs_error": 0.2},
    "ax": {"rmse": 0.6, "max_abs_error": 3.0},
    "ay": {"rmse": 0.6, "max_abs_error": 3.0},
}
FIELDS = tuple(LIMITS)


def q7_proxy() -> Vehicle:
    """Catalog geometry plus explicit approximations. See docs/road-test.md."""
    return Vehicle(
        "Audi Q7 e-tron proxy",
        mass_kg=2520,
        power_kw=275,
        drag_coeff=0.339,
        frontal_area_m2=2.86,
        max_torque_nm=700,
        max_rpm=5000,
        gear_ratios=[4.714, 3.143, 2.106, 1.667, 1.285, 1, 0.839, 0.667],
        final_drive=2.848,
        wheel_radius_m=0.38155,
        wheelbase_m=2.994,
        cornering_stiffness_f=120000,
        cornering_stiffness_r=120000,
        torque_curve={0: 350, 800: 500, 1250: 700, 3000: 700, 4000: 600, 5000: 450},
    )


@dataclass(frozen=True)
class Drive:
    time_us: np.ndarray
    observed: np.ndarray  # Columns in FIELDS order
    pedal: np.ndarray
    pressure_bar: np.ndarray
    steer_rad: np.ndarray


def align(signals: dict[str, np.ndarray]) -> Drive:
    """Use actual speed timestamps and only the latest available value of each signal."""
    start = max(series[0, 0] for series in signals.values())
    end = min(series[-1, 0] for series in signals.values())
    speed = signals["vehicle_speed"]
    t, v = speed[(speed[:, 0] >= start) & (speed[:, 0] <= end)].T
    if len(t) < STEPS + 1 or np.any(np.abs(np.diff(t) - 20000) > 2500) or np.any(v < 0):
        raise ValueError(
            "Need contiguous 50 Hz forward-speed samples for at least five seconds"
        )

    def latest(name):
        clock, x = signals[name].T
        index = np.searchsorted(clock, t, side="right") - 1
        if np.any(t - clock[index] > 15000):
            raise ValueError(f"Stale {name} sample")
        return x[index]

    angle = latest("steering_angle_calculated")
    sign = latest("steering_angle_calculated_sign")
    pedal = latest("accelerator_pedal") / 100
    if (
        not np.isin(sign, [0, 1]).all()
        or np.any((pedal < 0) | (pedal > 1))
        or np.any(angle < 0)
    ):
        raise ValueError("Invalid steering sign, magnitude or pedal reading")
    steer = np.deg2rad(angle * (1 - 2 * sign)) / STEERING_RATIO
    if np.any(np.abs(steer) > 0.7):
        raise ValueError("Steering exceeds the plant input range")
    return Drive(
        t.astype(np.int64),
        np.column_stack(
            (
                v / 3.6,
                np.deg2rad(latest("angular_velocity_omega_z")),
                latest("acceleration_x"),
                latest("acceleration_y"),
            )
        ),
        pedal,
        latest("brake_pressure"),
        steer,
    )


@dataclass(frozen=True)
class PedalMap:
    throttle_gain: float
    lift_deceleration: float  # effective pedal-off loss beyond model drag, m/s²
    pressure_gain: float  # m/s² per bar
    lag_steps: int

    def controls(self, drive: Drive) -> np.ndarray:
        indices = np.maximum(0, np.arange(len(drive.pedal)) - self.lag_steps)
        throttle = self.throttle_gain * drive.pedal[indices]
        brake = (
            self.lift_deceleration
            + self.pressure_gain * np.maximum(drive.pressure_bar, 0)
        ) / (0.8 * G)
        return np.column_stack((throttle.clip(0, 1), brake.clip(0, 1), drive.steer_rad))


LAGS = (0, 5, 10, 15, 20)


def calibration_data(drive: Drive):
    """Same moving samples and command history for every delay."""
    car = q7_proxy()
    speed = drive.observed[:, 0]
    idx = np.flatnonzero((speed > 1) & (np.arange(len(speed)) >= max(LAGS)))
    if len(idx) < STEPS:
        raise ValueError("Insufficient moving samples for pedal calibration")
    full = np.array([calc_wheel_force(car, float(v)) / car.mass for v in speed[idx]])
    resistance = np.array(
        [calc_resistance(car, float(v)) / car.mass for v in speed[idx]]
    )
    pressure = np.maximum(drive.pressure_bar[idx], 0)
    designs = {
        lag: np.column_stack(
            (full * drive.pedal[idx - lag], -np.ones(len(idx)), -pressure)
        )
        for lag in LAGS
    }
    return idx, designs, resistance


def calibrate(drive: Drive) -> PedalMap:
    """Fit pedal and pressure conversion on one recording, never on test data."""
    idx, designs, resistance = calibration_data(drive)
    target = drive.observed[idx, 2] + resistance
    return profile(designs, target)[0]


def profile(designs, y):
    valid = []
    curve = {}
    for lag, x in designs.items():
        c, _, rank, _ = np.linalg.lstsq(x, y, rcond=None)
        if rank != x.shape[1] or rank != 3 or not np.isfinite(c).all() or min(c) < 0:
            curve[str(lag)] = None
            continue
        loss = float(np.sqrt(np.mean((x @ c - y) ** 2)))
        curve[str(lag)] = loss
        valid.append((loss, lag, c))
    if not valid:
        raise ValueError("No identifiable nonnegative pedal map")
    _, lag, c = min(valid, key=lambda x: x[:2])
    return PedalMap(*map(float, c), lag), curve


@dataclass(frozen=True)
class Replay:
    measured: np.ndarray
    predicted: np.ndarray
    persistence: np.ndarray


def replay(drive: Drive, controls: np.ndarray) -> Replay:
    """Score every step after initialization. Windows share only their boundary."""
    count = (len(drive.time_us) - 1) // STEPS
    if count == 0 or controls.shape != (len(drive.time_us), 3):
        raise ValueError("Incomplete window or misaligned controls")
    car = q7_proxy()
    predicted = np.empty((count, STEPS, len(FIELDS)))
    dt = np.diff(drive.time_us) * 1e-6
    for w in range(count):
        first = w * STEPS
        vx, yaw = drive.observed[first, :2]
        model = DynamicsModel(car, initial_vx=float(vx))
        model.state.yaw_rate = float(yaw)
        # Initial no-slip approximation at the rear axle. No vy is recorded.
        model.state.vy = car.cg_to_rear * float(yaw)
        for i in range(STEPS):
            j = first + i
            state = model.step(float(dt[j]), *map(float, controls[j]))
            predicted[w, i] = [state[field] for field in FIELDS]
    if not np.isfinite(predicted).all():
        raise ValueError("Non-finite rollout")
    measured = drive.observed[1 : 1 + count * STEPS].reshape(predicted.shape)
    held = np.broadcast_to(
        drive.observed[: count * STEPS : STEPS, None, :], predicted.shape
    )
    return Replay(measured, predicted, held)


def summarize(run: Replay) -> dict:
    def score(selection):
        truth = run.measured[:, selection]
        errors = run.predicted[:, selection] - truth
        baseline = run.persistence[:, selection] - truth
        stats = {}
        for j, field in enumerate(FIELDS):
            e = errors[..., j]
            rmse = float(np.sqrt(np.mean(e**2)))
            peak = float(np.max(np.abs(e)))
            bounds = LIMITS[field]
            stats[field] = {
                "rmse": rmse,
                "max_abs_error": peak,
                "bias": float(e.mean()),
                "persistence_rmse": float(np.sqrt(np.mean(baseline[..., j] ** 2))),
                "passed": rmse <= bounds["rmse"] and peak <= bounds["max_abs_error"],
            }
        return stats

    metrics = score(slice(None))
    return {
        "windows": len(run.measured),
        "samples": len(run.measured) * STEPS,
        "passed": all(s["passed"] for s in metrics.values()),
        "metrics": metrics,
        "horizons": {str(h): score(h * HZ - 1) for h in (1, 3, 5)},
    }
