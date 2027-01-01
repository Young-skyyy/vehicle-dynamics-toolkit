"""Export local, already licensed recordings to paired-yaw windows offline."""

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from vehicle_dynamics_toolkit.simulation import reference_vehicle

from .a2d2_source import ARCHIVES, UNITS, load_recording
from .replay_inputs import audi, ioniq
from .road_test import STEPS, TEST_RUNS, q7_proxy


def _vehicle(kit):
    car = reference_vehicle() if kit else q7_proxy()
    params = {
        "name": car.name,
        "mass_kg": car.mass,
        "power_kw": car.power / 1000,
        "drag_coeff": car.cd,
        "frontal_area_m2": car.area,
        "rolling_coeff": car.rolling_coeff,
        "max_torque_nm": car.max_torque,
        "idle_rpm": car.idle_rpm,
        "max_rpm": car.max_rpm,
        "gear_ratios": car.gear_ratios,
        "final_drive": car.final_drive,
        "wheel_radius_m": car.wheel_radius,
        "trans_efficiency": car.trans_efficiency,
        "torque_curve": car.torque_curve,
        "wheelbase_m": car.wheelbase,
        "cg_to_front_m": car.cg_to_front,
        "cornering_stiffness_f": car.cornering_stiffness_f,
        "cornering_stiffness_r": car.cornering_stiffness_r,
        "yaw_inertia": car.yaw_inertia,
    }
    if kit:
        # Preserve the original conditional proxy, including its zero road loads.
        params.update(
            name="IONIQ 5 proxy",
            mass_kg=2254,
            wheelbase_m=3,
            cg_to_front_m=1.563,
            yaw_inertia=2193,
            cornering_stiffness_f=234008,
            cornering_stiffness_r=234008,
            drag_coeff=0,
            rolling_coeff=0,
        )
    return params


def _export(record, prefix, out, *, kit):
    data = record.samples
    inputs = (
        ("vx", "vy", "yaw", "steer")
        if kit
        else ("vx", "yaw", "steer", "throttle", "brake")
    )
    (yaw,) = record.paired_observations(("yaw",), inputs)
    t, v, d = (data[k] for k in ("t", "vx", "steer"))
    vehicle = _vehicle(kit)
    count, tail = divmod(len(t) - 1, STEPS)
    excluded, windows = {}, []
    for w in range(count):
        i = STEPS * w
        span = slice(i, i + STEPS + 1)
        reasons = []
        if kit and min(v[span]) < 2:
            reasons.append("vx < 2 m/s")
        if kit and max(abs(d[span])) > 0.7:
            reasons.append("abs(steer) > 0.7 rad")
        if reasons:
            excluded[w] = reasons
            continue
        stem = f"{prefix}-{w}"
        vy = (
            data["vy"][i]
            if kit
            else (vehicle["wheelbase_m"] - vehicle["cg_to_front_m"]) * float(yaw[i])
        )
        config = {
            "plant": "paired-yaw",
            "initial": {"vy": float(vy)},
            "vehicle": vehicle,
            "planar": {"mu": 1.1 if kit else 1.0},
        }
        (out / f"{stem}.json").write_text(
            json.dumps(config, allow_nan=False), encoding="utf8"
        )
        with (out / f"{stem}.csv").open("x", newline="", encoding="utf8") as f:
            writer = csv.writer(f)
            writer.writerow(("dt", "vx", "steer", "yaw_rate", "throttle", "brake"))
            for j in range(i, i + STEPS + 1):
                dt = (
                    float(t[j + 1] - t[j]) * (1.0 if kit else 1e-6)
                    if j < i + STEPS
                    else 0.0
                )
                pedals = (0, 0) if kit else data["controls"][j, :2]
                writer.writerow(map(float, (dt, v[j], d[j], yaw[j], *pedals)))
        windows.append(stem)
    return dict(
        record.manifest(),
        windows=windows,
        excluded=excluded,
        incomplete_steps=tail,
        samples=len(t),
    )


def _synthetic():
    t = np.arange(STEPS + 1) * 20000
    raw = {k: np.column_stack((t, np.zeros(len(t)))) for k in UNITS}
    raw["vehicle_speed"][:, 1] = 36
    raw["accelerator_pedal"][:, 1] = 12
    raw["steering_angle_calculated"][:, 1] = np.linspace(0, 32, len(t))
    raw["angular_velocity_omega_z"][:, 1] = np.linspace(0, 6, len(t))
    return audi(raw)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--audi", type=Path)
    source.add_argument("--ioniq", type=Path)
    source.add_argument("--synthetic", action="store_true")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    out = args.output
    out.mkdir(parents=True, exist_ok=False)
    records = {}
    if args.synthetic:
        records["synthetic"] = _export(_synthetic(), "synthetic", out, kit=False)
    elif args.audi:
        for n, key in enumerate(TEST_RUNS, 1):
            record = audi(load_recording(args.audi, key))
            records[key] = dict(
                _export(record, f"A{n}", out, kit=False), verified_sha256=ARCHIVES[key]
            )
    else:
        from matio import load_from_mat

        for n in range(1, 10):
            path = args.ioniq / f"dynamic_driving_asphalt_a_{n}.mat"
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            record = ioniq(load_from_mat(str(path))["data"][0, 0])
            records[path.name] = dict(
                _export(record, f"I{n}", out, kit=True), observed_sha256=digest
            )
    # A partial directory after a read error is not a completed export.
    (out / "manifest.json").write_text(
        json.dumps(records, indent=2, allow_nan=False), encoding="utf8"
    )


if __name__ == "__main__":
    main()
