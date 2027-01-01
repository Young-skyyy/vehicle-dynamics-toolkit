"""Paired, fixed-domain R25 experiments. No default plant changes."""

import json
import math as m
from pathlib import Path

import numpy as np

from .planar import PlanarConfig
from .simulation import DriverInput, DynamicsModel, reference_vehicle
from .verification.physical_validation import physics_report

M, I, A, B, G, MU = 1500.0, 2610.0, 1.2, 1.45, 9.8, 0.70
limits = np.array([B, A]) * M * G * MU / (A + B)
dt = 0.02
PROFILES = {"straight": (0.0, 0.6), "light": (0.03, 0.2), "boundary": (0.03, 0.6)}


def _unique(pairs):
    if len(dict(pairs)) != len(pairs):
        raise ValueError("duplicate JSON field")
    return dict(pairs)


def load_config(path):
    return json.loads(
        Path(path).read_text(encoding="utf-8-sig"), object_pairs_hook=_unique
    )


def _profiles(config):
    if (
        not isinstance(config, dict)
        or set(config) != {"schema", "profiles"}
        or config["schema"] != "r25.v1"
    ):
        raise ValueError(
            "Expected exactly schema=r25.v1 and profiles. RefSedan, 90 km/h, mu=0.70 are fixed."
        )
    profiles = config["profiles"]
    if (
        not isinstance(profiles, list)
        or not profiles
        or not all(isinstance(x, str) and x in PROFILES for x in profiles)
        or len(profiles) != len(set(profiles))
    ):
        raise ValueError(
            "Choose a nonempty list of unique profiles: straight, light, boundary"
        )
    return profiles


def _inputs(angle, brake):
    def clip(x):
        return min(1.0, max(0.0, x))

    return [
        DriverInput(
            0.0,
            brake * (clip((i - 100) / 20) - clip((i - 200) / 20)),
            angle * clip((i - 20) / 40),
        )
        for i in range(250)
    ]


names = [
    "t_s",
    "steer_rad",
    "brake",
    "X_m",
    "Y_m",
    "psi_rad",
    "vx_mps",
    "vy_mps",
    "r_radps",
    "speed_kmh",
    "FxF_N",
    "FyF_N",
    "FxR_N",
    "FyR_N",
    "useF",
    "useR",
]


def _kernel(new, n, commands):
    kw = (
        {"planar": PlanarConfig(mu=MU, front_brake=0.60, max_step=0.005 / n)}
        if new
        else {}
    )
    car = DynamicsModel(reference_vehicle(), initial_vx=25.0, **kw)
    rows = [[0.0] * 6 + [25.0, 0.0, 0.0, 90.0] + [0.0] * 6]
    for i, u in enumerate(commands, 1):
        for _ in range(n):
            car.step_input(dt / n, u)
        s = car.state
        x, y, r = s.vx, s.vy, s.yaw_rate
        if x <= 0:
            raise ValueError("R25 requires forward rolling")
        if new:
            e = car.last_planar_step.end
            f, h = e.front, e.rear
            forces = f.fx, f.fy, h.fx, h.fy
        else:
            # Diagnostic split only. No legacy longitudinal axle outputs.
            total = -0.8 * M * G * u.brake
            forces = (
                0.6 * total,
                80000 * (u.steer - (y + A * r) / x),
                0.4 * total,
                -70000 * (y - B * r) / x,
            )
        use = np.hypot(*np.reshape(forces, (2, 2)).T) / limits
        rows.append(
            [
                i * dt,
                u.steer,
                u.brake,
                s.position_x,
                s.position_y,
                s.heading,
                x,
                y,
                r,
                3.6 * m.hypot(x, y),
                *forces,
                *use,
            ]
        )
    return np.array(rows)


def _save(path, rows, fields):
    np.savetxt(path, rows, delimiter=",", header=",".join(fields), comments="")


def _write(path, data):
    path.write_text(json.dumps(data, allow_nan=False, indent=2), encoding="utf8")


def _metrics(series, ref):
    e = abs(series[1:, 3:14] - ref)
    if not np.isfinite(series).all() or not np.isfinite(e).all():
        raise ValueError("nonfinite simulation or reference")
    return {
        "pos_m": np.hypot(*e[:, :2].T).max(),
        "yaw_rad_s": e[:, 5].max(),
        "speed_kmh": e[:, 6].max(),
        "force_N": e[:, 7:].max(),
    }


def _delta(a, b):
    return {
        "end_gap_m": m.dist(a[-1, :2], b[-1, :2]),
        "peak_yaw_gap_deg_s": float(np.max(np.abs(np.degrees(a[:, 5] - b[:, 5])))),
    }


def _one(profile, folder, reference):
    folder.mkdir()
    angle, brake = PROFILES[profile]
    commands = _inputs(angle, brake)
    models = {}
    traces = []
    refs = []
    errors = {}
    checks = {}
    for k, key in enumerate(("legacy", "planar")):
        raw, fine = (_kernel(k, n, commands) for n in (1, 2))
        ref = reference(k, commands)
        refs.append(ref)
        traces.append(raw)
        _save(folder / (key + ".csv"), raw, names)
        _save(
            folder / (key + "_ref.csv"),
            np.column_stack((np.arange(1, 251) * dt, ref)),
            ["t_s"] + names[3:14],
        )
        errors[key + "1"] = _metrics(raw, ref)
        errors[key + "2"] = _metrics(fine, ref)
        models[key] = {
            "peak_use_pct": (raw[:, 14:].max(axis=0) * 100).round(6).tolist(),
            "end_speed_kmh": raw[-1, 9],
            "max_position_error_m": errors[key + "1"]["pos_m"],
            "half_step_error_m": errors[key + "2"]["pos_m"],
        }
        checks[key + "_inputs_held"] = np.array_equal(raw[:, :3], fine[:, :3])
        if not angle:
            checks[key + "_straight"] = bool(np.all(raw[:, [4, 5, 7, 8, 11, 13]] == 0))
        if k:
            checks["planar_circle"] = bool(
                max(raw[:, 14:].max(), fine[:, 14:].max()) <= 1 + 1e-12
            )
            # Regression ceilings from the accepted three cases, not accuracy claims.
            bounds = {
                "pos_m": 2e-6,
                "yaw_rad_s": 4e-7,
                "speed_kmh": 3e-6,
                "force_N": 0.004,
            }
            checks["planar_reference"] = all(
                errors[key + n][col] <= limit
                for col, limit in bounds.items()
                for n in ("1", "2")
            )
        else:
            # Legacy integration has known first-order error. Check it separately.
            budgets = {
                "pos_m": 0.41,
                "yaw_rad_s": 0.003,
                "speed_kmh": 0.0041,
                "force_N": 47.0,
            }
            checks["legacy_regression"] = all(
                errors["legacy2"][field] <= errors["legacy1"][field] <= limit
                for field, limit in budgets.items()
            )
    old, new = traces
    checks["paired"] = np.array_equal(old[:, :3], new[:, :3]) and np.array_equal(
        old[0], new[0]
    )
    if not angle:
        checks["straight_reference"] = bool(np.allclose(*refs, atol=1e-12, rtol=1e-12))
    checks["expected_regime"] = bool(
        (old[:, 14:].max() > 1 + 1e-12) == (profile == "boundary")
        and (new[:, 14:].max() >= 1 - 1e-12) == (profile == "boundary")
    )
    _write(folder / "errors.json", errors)
    return dict(
        steer_rad=angle,
        brake=brake,
        **models,
        observed=_delta(old[:, 3:], new[:, 3:]),
        reference=_delta(*refs),
        checks=checks,
        legacy_exceeds_limit=bool(old[:, 14:].max() > 1 + 1e-12),
    )


def run_experiment(config, output):
    """Run the same versioned request as the CLI. Never overwrite a prior run."""
    profiles = _profiles(config)
    try:
        from .verification.r25_reference import reference
    except ImportError as exc:
        raise ImportError(
            "R25 reference requires SciPy. Install the experiment extra."
        ) from exc
    folder = Path(output)
    folder.mkdir(parents=True, exist_ok=False)
    _write(folder / "experiment.json", config)
    physics = physics_report()
    _write(folder / "physics.json", physics)
    results = {name: _one(name, folder / name, reference) for name in profiles}
    passed = physics["passed"] and all(
        all(r["checks"].values()) for r in results.values()
    )
    report = {
        "schema": "r25.v1",
        "status": "completed",
        "verification_passed": passed,
        "analytical_checks": physics["checks"],
        "analytical_passed": physics["passed"],
        "vehicle": "RefSedan",
        "initial_speed_kmh": 90,
        "mu": 0.70,
        "dt_s": dt,
        "duration_s": 5,
        "axle_order": ["front", "rear"],
        "legacy": "estimated demand, 60/40 split; no circle limit",
        "planar": "simulated delivered wheel forces, static loads, no ABS",
        "real_vehicle_accuracy": "NOT_VALIDATED",
        "historical_locks": "NOT_RUN",
        "profiles": results,
        "output": str(folder.resolve()),
    }
    _write(folder / "report.json", report)
    return report
