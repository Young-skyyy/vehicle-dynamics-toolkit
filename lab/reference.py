"""Compare two yaw models and audit the shared longitudinal input on A2D2."""

import argparse
import json
from dataclasses import replace
from importlib.metadata import version
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from vehicle_dynamics_toolkit.vehicle import calc_acceleration

from .a2d2 import PUBLISHED, verify, write_json
from .a2d2_source import ARCHIVES, load_recording
from .identification import identify
from .road_test import CALIBRATION, STEPS, TEST_RUNS, align, q7_proxy, replay, summarize

REPORT = PUBLISHED.with_name("reference.json")


def commonroad(d, controls, *, measured_speed=False):
    """Rear-axle KS. Use the same angle hold and forward speed boundary as the toolkit."""
    from vehiclemodels.vehicle_dynamics_ks import vehicle_dynamics_ks

    car = q7_proxy()
    # Input bounds are deliberately inactive. Check that on every interval.
    params = SimpleNamespace(
        a=car.cg_to_front,
        b=car.cg_to_rear,
        steering=SimpleNamespace(min=-0.7, max=0.7, v_min=-1, v_max=1),
        longitudinal=SimpleNamespace(v_min=0, v_max=100, v_switch=100, a_max=20),
    )
    windows = (len(d.time_us) - 1) // STEPS
    result = np.empty((windows, STEPS, 2))
    dt = np.diff(d.time_us) * 1e-6
    for j in range(windows):
        v = float(d.observed[j * STEPS, 0])
        for k in range(STEPS):
            i = j * STEPS + k
            gas, brake, delta = map(float, controls[i])
            ax = calc_acceleration(car, v, gas, brake=brake)
            # Constant steering and acceleration within this interval. Neither
            # position nor heading feeds back into speed or yaw derivative.
            state = [0.0, 0.0, delta, v, 0.0]
            command = [0.0, ax]
            rhs = vehicle_dynamics_ks(state, command, params)
            if rhs[3] != ax:
                raise ValueError("Unexpected CommonRoad command clipping")
            v = max(0.0, v + dt[i] * rhs[3])
            state[3] = float(d.observed[i + 1, 0]) if measured_speed else v
            result[j, k] = v, vehicle_dynamics_ks(state, command, params)[4]
    return result


def decompose(d, run):
    """Exact speed-error identity. IMU integration is diagnostic only."""
    n = len(run.measured) * STEPS
    dt = np.diff(d.time_us[: n + 1]).reshape(-1, STEPS) * 1e-6
    imu = d.observed[:n, 2].reshape(-1, STEPS)
    acceleration_gap = np.cumsum((run.predicted[:, :, 2] - imu) * dt, axis=1)
    closure = np.cumsum(imu * dt, axis=1) - (
        run.measured[:, :, 0] - run.persistence[:, :, 0]
    )
    np.testing.assert_allclose(
        acceleration_gap + closure,
        run.predicted[:, :, 0] - run.measured[:, :, 0],
        atol=1e-10,
        rtol=0,
    )
    return acceleration_gap, closure


def metrics(e):
    return {
        "rmse": float(np.sqrt(np.mean(e**2))),
        "peak": float(np.max(np.abs(e))),
        "bias": float(e.mean()),
    }


def compare(d, maps, expected):
    errors = {}
    # Cross coefficients and delay to isolate each change without refitting.
    variants = {
        **maps,
        "imu_at_speed_delay": replace(maps["imu"], lag_steps=maps["speed"].lag_steps),
        "speed_at_imu_delay": replace(maps["speed"], lag_steps=maps["imu"].lag_steps),
    }
    for name, pedal in variants.items():
        controls = pedal.controls(d)
        run = replay(d, controls)
        truth = run.measured[:, :, 0]
        errors[name] = run.predicted[:, :, 0] - truth
        if name != "published":
            continue
        verify(summarize(run)["metrics"], expected["metrics"])
        ks = commonroad(d, controls)
        np.testing.assert_allclose(
            ks[:, :, 0], run.predicted[:, :, 0], atol=1e-10, rtol=0
        )
        yaw = run.measured[:, :, 1]
        errors["ks_speed"] = ks[:, :, 0] - truth
        errors["ks_yaw"] = ks[:, :, 1] - yaw
        errors["conditional_ks_yaw"] = (
            commonroad(d, controls, measured_speed=True)[:, :, 1] - yaw
        )
        errors["toolkit_yaw"] = run.predicted[:, :, 1] - yaw
        errors["acceleration_gap"], errors["closure"] = decompose(d, run)
    return run.persistence[:, 0, 0], errors


def aggregate(start, errors):
    low = start < 5
    near = start < 0.5
    groups = {
        "all": start >= 0,
        "low": low,
        "near_rest": near,
        "moving_low": low & ~near,
        "faster": ~low,
    }
    result = {}
    for name, mask in groups.items():
        if not mask.any():
            continue
        e = errors["published"][mask]
        gap = errors["acceleration_gap"][mask]
        closure = errors["closure"][mask]
        result[name] = {
            "windows": int(mask.sum()),
            "samples": int(e.size),
            "speed": {
                k: metrics(errors[k][mask])
                for k in (
                    "published",
                    "ks_speed",
                    "imu",
                    "speed",
                    "imu_at_speed_delay",
                    "speed_at_imu_delay",
                )
            },
            "yaw": {
                k: metrics(errors[k][mask])
                for k in ("toolkit_yaw", "ks_yaw", "conditional_ks_yaw")
            },
            "speed_sse_fraction": float(
                np.sum(e**2) / np.sum(errors["published"] ** 2)
            ),
            "residual": {
                "acceleration_gap": metrics(gap),
                "closure": metrics(closure),
                "twice_cross_mean": float(2 * np.mean(gap * closure)),
            },
        }
    return result


def study(cache):
    package = version("commonroad-vehicle-models")
    if package != "3.0.2":
        raise ValueError("Install the pinned reference extra")
    published = json.loads(PUBLISHED.read_text())
    maps, fit = identify(align(load_recording(cache, CALIBRATION)))
    verify(fit["maps"]["published"], published["pedal_map"])
    result = {
        "commonroad": package,
        "archives": ARCHIVES,
        "calibration": fit,
        "recordings": {},
    }
    starts = []
    runs = []
    for key in TEST_RUNS:
        d = align(load_recording(cache, key))
        initial, errors = compare(d, maps, published["results"][key])
        stats = aggregate(initial, errors)
        j, k = np.unravel_index(
            abs(errors["published"]).argmax(), errors["published"].shape
        )
        stats["worst"] = {
            "window": int(j + 1),
            "step": int(k + 1),
            "signed_mps": {
                name: float(errors[name][j, k])
                for name in ("published", "imu", "speed", "acceleration_gap", "closure")
            },
        }
        result["recordings"][key] = stats
        starts.append(initial)
        runs.append(errors)
    result["pooled"] = aggregate(
        np.concatenate(starts),
        {k: np.concatenate([r[k] for r in runs]) for k in runs[0]},
    )
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cache", type=Path, default=Path("build/a2d2"))
    parser.add_argument("--output", type=Path, default=Path("build/reference.json"))
    parser.add_argument("--verify", action="store_true")
    args = parser.parse_args()
    summary = study(args.cache)
    if args.verify:
        verify(summary, json.loads(REPORT.read_text()))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    write_json(args.output, summary)
    print(args.output, summary["pooled"]["all"])
