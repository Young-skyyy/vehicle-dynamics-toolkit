"""Paired identification on one drive. No test recording enters a fit."""

from dataclasses import asdict

import numpy as np

from vehicle_dynamics_toolkit.vehicle import G, calc_wheel_force

from .road_test import HZ, LAGS, calibrate, calibration_data, profile, q7_proxy

NAMES = ("throttle_gain", "lift_deceleration", "pressure_gain")


def matched_intervals(d):
    """Integrate both targets over the same disjoint moving seconds."""
    idx, designs, load = calibration_data(d)
    n = len(d.time_us)
    starts = np.arange(max(LAGS), n - HZ, HZ)
    ticks = starts[:, None] + np.arange(HZ)
    v = d.observed[:, 0]
    good = (v[ticks] > 1).all(axis=1) & (v[starts + HZ] > 1)
    starts, ticks = starts[good], ticks[good]
    if len(starts) < 3:
        raise ValueError("Insufficient moving intervals")
    pos = np.searchsorted(idx, ticks)
    dt = np.diff(d.time_us)[ticks] * 1e-6
    duration = dt.sum(axis=1)
    w = dt / duration[:, None]
    resistance = (w * load[pos]).sum(axis=1)
    targets = {
        "imu": (w * d.observed[ticks, 2]).sum(axis=1) + resistance,
        "speed": (v[starts + HZ] - v[starts]) / duration + resistance,
    }
    X = {lag: (w[:, :, None] * x[pos]).sum(axis=1) for lag, x in designs.items()}
    return starts, X, targets


def condition(x):
    # Column scaling removes the arbitrary choice of pressure units.
    norm = np.linalg.norm(x, axis=0)
    if np.any(norm == 0):
        raise ValueError("Unexcited column")
    singular = np.linalg.svd(x / norm, compute_uv=False)
    return {
        "rank": int(np.linalg.matrix_rank(x)),
        "columns": x.shape[1],
        "scaled_singular_values": singular.tolist(),
    }


def bands(samples):
    return {
        key: np.percentile(col, [2.5, 50, 97.5]).tolist()
        for key, col in zip(NAMES, np.asarray(samples).T, strict=True)
    }


def bootstrap(starts, X, targets, draws=500):
    """Paired time-block resampling. Reselect delay inside each draw."""
    rng = np.random.default_rng(42)
    block = starts // (20 * HZ)
    groups = [np.flatnonzero(block == i) for i in np.unique(block)]
    if len(groups) < 2:
        raise ValueError("Need multiple time blocks")
    samples = {k: [] for k in targets}
    lags = {k: [] for k in targets}
    for _ in range(draws):
        idx = np.concatenate(
            [groups[i] for i in rng.integers(len(groups), size=len(groups))]
        )
        x = {k: v[idx] for k, v in X.items()}
        try:
            fits = {k: profile(x, y[idx])[0] for k, y in targets.items()}
        except ValueError:
            continue
        for k, fit in fits.items():
            samples[k].append([getattr(fit, n) for n in NAMES])
            lags[k].append(fit.lag_steps)
    if not samples["imu"]:
        raise ValueError("No identifiable paired draws")
    car = q7_proxy()
    force = calc_wheel_force(car, 0) / car.mass
    return {
        "breakaway_pct": {
            k: np.percentile(
                100
                * (np.asarray(vals)[:, 1] + car.rolling_coeff * G)
                / (force * np.asarray(vals)[:, 0]),
                [2.5, 50, 97.5],
            ).tolist()
            for k, vals in samples.items()
        },
        "blocks": len(groups),
        "draws": draws,
        "accepted": len(samples["imu"]),
        "delay_counts": {
            k: {str(l): v.count(l) for l in LAGS} for k, v in lags.items()
        },
        "percentiles": {k: bands(v) for k, v in samples.items()},
        "speed_minus_imu": bands(np.array(samples["speed"]) - np.array(samples["imu"])),
    }


def identify(d):
    starts, X, targets = matched_intervals(d)
    maps = {"published": calibrate(d)}
    report = {"moving_seconds": len(starts), "bootstrap": bootstrap(starts, X, targets)}
    car = q7_proxy()
    for name, y in targets.items():
        m, curve = profile(X, y)
        maps[name] = m
        x = X[m.lag_steps]
        report[name] = {
            "profile_rmse_mps2": curve,
            "design": condition(x),
            "with_free_rolling_coefficient": condition(
                np.column_stack((x, G * x[:, 1]))
            ),
            "target_rmse_mps2": {
                k: float(
                    np.sqrt(
                        np.mean((x @ np.array([getattr(m, n) for n in NAMES]) - z) ** 2)
                    )
                )
                for k, z in targets.items()
            },
        }
    report["maps"] = {k: asdict(v) for k, v in maps.items()}
    report["zero_pressure_breakaway_pedal_pct"] = {
        k: 100
        * (m.lift_deceleration + car.rolling_coeff * G)
        * car.mass
        / (m.throttle_gain * calc_wheel_force(car, 0))
        if m.throttle_gain
        else None
        for k, m in maps.items()
    }
    return maps, report
