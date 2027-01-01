"""Run paired R18 replays from raw archives and an archived R10 simulation.py."""

import argparse
import cmath
import csv
import hashlib
import importlib.util
import json
import sys
import time
from pathlib import Path

import numpy as np

from lab.a2d2_source import load_recording
from lab.contact_observation import constrained_ay
from lab.replay_inputs import audi, ioniq
from lab.road_test import FIELDS, TEST_RUNS, q7_proxy
from vehicle_dynamics_toolkit.simulation import (
    DynamicsModel,
    PlanarConfig,
    reference_vehicle,
)


def save_manifest(path, replay, size, excluded):
    count = (size - 1) // 250
    path.write_text(
        json.dumps(
            dict(
                replay.manifest(),
                samples=size,
                windows=count,
                incomplete_steps=(size - 1) % 250,
                excluded=excluded,
                scoring="paired observations, independence not established",
            ),
            indent=2,
        ),
        encoding="utf8",
    )


def interval_ay(start_velocity, start_heading, end, dt):
    """CG momentum change per unit mass in axes fixed at the end of the hold."""
    previous = start_velocity * cmath.exp(1j * (start_heading - end.heading))
    return (end.vy - previous.imag) / dt


def run_audi(old, data, output):
    for key in TEST_RUNS:
        replay = audi(load_recording(data, key))
        d = replay.samples
        u = d["controls"]
        n = (len(u) - 1) // 250
        obs = np.column_stack(
            replay.paired_observations(
                ("vx", "yaw", "ax", "ay"), ("vx", "yaw", "steer", "throttle", "brake")
            )
        )
        truth = obs[1 : n * 250 + 1].reshape(n, 250, 4)
        # Preserve frozen outputs separately. The bus sample support is unknown.
        replay.audit["free_ay"] = {
            "units": "m/s²",
            "original": "unchanged R10 readout and planar endpoint generator",
            "interval": "CG velocity change / dt, axes fixed at end heading",
            "planar_impulse": "world net impulse / (mass * dt), same axes",
            "contact": "any constrained substep, endpoint sign may be grid-sensitive",
            "bus_support": "unknown, diagnostic only",
        }
        replay.audit["planar_constraint"] = (
            "free and conditional diagnostic_ay in m/s² at CG, held-input left limit "
            "on feasible two-axle lateral constraint, original endpoint where applied=false"
        )
        save_manifest(output / (key + "-audit.json"), replay, len(u), {})
        np.savez(
            output / (key + ".npz"),
            truth=truth,
            t=d["t"],
            u=u,
            obs=obs,
            pressure=d["pressure"],
        )
        for kind in ["r10", "default", "planar", "r10_cond", "planar_cond"]:
            start = time.perf_counter()
            arr = np.full_like(truth, np.nan)
            if kind.startswith("planar"):
                constrained = np.zeros(truth.shape[:2], dtype=bool)
                estimate = np.full(truth.shape[:2], np.nan)
                config = PlanarConfig()
            diagnostic = kind in ("r10", "planar")
            if diagnostic:
                mean = np.full(truth.shape[:2], np.nan)
                if kind == "planar":
                    impulse = np.full_like(mean, np.nan)
                    contact = np.zeros_like(mean, dtype=bool)
            car = q7_proxy()
            fails = []
            calls = 0
            for w in range(n):
                i = w * 250
                vx, r = obs[i, :2]
                model = (
                    old.DynamicsModel(car, vx)
                    if kind.startswith("r10")
                    else DynamicsModel(
                        car,
                        vx,
                        planar=config if kind.startswith("planar") else None,
                    )
                )
                model.state.yaw_rate = float(r)
                model.state.vy = car.cg_to_rear * float(r)
                for j in range(i, i + 250):
                    if kind.endswith("cond"):
                        model.state.vx = float(obs[j, 0])
                    try:
                        dt = float(d["t"][j + 1] - d["t"][j]) * 1e-6
                        if diagnostic:
                            before = complex(model.state.vx, model.state.vy)
                            heading = model.state.heading
                        state = model.step(dt, *map(float, u[j]))
                        if diagnostic:
                            mean[w, j - i] = interval_ay(
                                before, heading, model.state, dt
                            )
                        if kind.startswith("planar"):
                            if model.last_planar_step is None:
                                raise RuntimeError("planar bypass")
                            calls += 1
                            recovered = constrained_ay(
                                car, config, model.last_planar_step
                            )
                            constrained[w, j - i] = recovered is not None
                            estimate[w, j - i] = (
                                state["ay"] if recovered is None else recovered
                            )
                            if diagnostic:
                                step = model.last_planar_step
                                impulse[w, j - i] = step.mean_acceleration(
                                    [step], car.mass, heading=model.state.heading
                                )[1]
                                contact[w, j - i] = bool(step.contacts)
                        arr[w, j - i] = [state[k] for k in FIELDS]
                    except (ArithmeticError, ValueError, RuntimeError) as e:
                        fails.append([w, j, str(e)])
                        break
            elapsed = time.perf_counter() - start
            if diagnostic:
                channels = {"velocity_ay": mean}
                if kind == "planar":
                    channels.update(impulse_ay=impulse, contact=contact)
                if not all(np.isfinite(a).all() for a in channels.values()):
                    raise ValueError(
                        f"Incomplete acceleration diagnostics for {key} {kind}"
                    )
                np.savez(output / (key + kind + "-interval.npz"), **channels)
            if kind.startswith("planar"):
                np.savez(
                    output / (key + kind + "-constraint.npz"),
                    diagnostic_ay=estimate,
                    applied=constrained,
                )
            np.save(output / (key + kind + ".npy"), arr)
            (output / (key + kind + ".json")).write_text(
                json.dumps([elapsed, calls, fails])
            )
            print(key, kind, elapsed, calls, flush=True)
            if fails or not np.isfinite(arr).all():
                raise RuntimeError((key, kind, fails[:1]))


def run_ioniq(old, p, output):
    from matio import load_from_mat

    c = reference_vehicle()
    c.mass = 2254
    c.cg_to_front = 1.563
    c.cg_to_rear = 1.437
    c.wheelbase = 3
    c.yaw_inertia = 2193
    c.cornering_stiffness_f = c.cornering_stiffness_r = 234008
    c.cd = c.rolling_coeff = 0
    rows = []
    times = np.zeros(2)
    data = []
    for k in range(1, 10):
        q = load_from_mat(str(p / f"dynamic_driving_asphalt_a_{k}.mat"))["data"][0, 0]
        replay = ioniq(q)
        r, ay = replay.paired_observations(("yaw", "ay"), ("vx", "vy", "yaw", "steer"))
        t, v, vy, d = [replay.samples[k] for k in ("t", "vx", "vy", "steer")]
        excluded = {}
        total = (len(t) - 1) // 250
        used = 0
        for w in range(total):
            i = 250 * w
            sl = slice(i, i + 251)
            reasons = []
            if min(v[sl]) < 2:
                reasons.append("vx < 2 m/s")
            if max(abs(d[sl])) > 0.7:
                reasons.append("abs(steer) > 0.7 rad")
            if reasons:
                excluded[w] = reasons
                continue
            used += 1
            for sign in [1, -1]:
                errs = []
                for tag in [0, 1]:
                    start = time.perf_counter()
                    err = []
                    obj = (
                        DynamicsModel(c, float(v[i]), planar=PlanarConfig(mu=1.1))
                        if tag
                        else old.DynamicsModel(c, float(v[i]))
                    )
                    s = obj.state
                    s.vy = float(vy[i])
                    s.yaw_rate = float(r[i])
                    for j in range(i, i + 250):
                        s.vx = float(v[j])
                        dt = float(t[j + 1] - t[j])
                        h = s.heading
                        z = complex(s.vx, s.vy - c.cg_to_rear * s.yaw_rate)
                        obj.step(dt, 0, 0, sign * float(d[j]))
                        if tag and obj.last_planar_step is None:
                            raise RuntimeError("planar bypass")
                        a = (
                            complex(s.vx, s.vy - c.cg_to_rear * s.yaw_rate)
                            - z * cmath.exp(1j * (h - s.heading))
                        ) / dt
                        err.append([s.yaw_rate - r[j + 1], a.imag - ay[j + 1]])
                    times[tag] += time.perf_counter() - start
                    errs.append(err)
                data.append((sign, np.array(errs)))
                for l, field in enumerate(["yaw_rate", "ay_ra"]):
                    a, b = np.array(errs)[:, :, l]
                    A = np.mean(a * a) ** 0.5
                    B = np.mean(b * b) ** 0.5
                    rows.append(
                        [k, w, t[i], sign, field, A, B, B - A, max(abs(a)), max(abs(b))]
                    )
        if not all(np.isfinite(e).all() for _, e in data):
            raise ValueError("Nonfinite KIT replay")
        print(k, replay.audit["export_check"], flush=True)
        save_manifest(output / f"kit-{k}-audit.json", replay, len(t), excluded)
        print(
            k,
            total,
            used,
            "corr",
            np.corrcoef(d, r)[0, 1],
            "dt",
            min(np.diff(t)),
            max(np.diff(t)),
            flush=True,
        )
    for sign in [1, -1]:
        E = np.stack([e for s, e in data if s == sign])
        R = np.mean(E**2, axis=2) ** 0.5
        print(
            sign,
            E.shape,
            np.mean(E**2, axis=(0, 2)) ** 0.5,
            np.max(abs(E), axis=(0, 2)),
            np.sum(R[:, 1] < R[:, 0] - 1e-9, 0),
            np.sum(R[:, 1] > R[:, 0] + 1e-9, 0),
        )
    print("runtime", times)
    with open(output / "ioniq-windows.csv", "w", newline="") as f:
        csv.writer(f).writerows(
            [
                [
                    "file",
                    "window",
                    "t",
                    "sign",
                    "field",
                    "r10",
                    "planar",
                    "delta",
                    "peakA",
                    "peakB",
                ],
                *rows,
            ]
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("r10", "audi", "kit", "output"):
        parser.add_argument("--" + name, type=Path, required=True)
    args = parser.parse_args()
    if (
        hashlib.sha256(args.r10.read_bytes()).hexdigest()
        != "9686a68afb00fec3564be4ac1306be3b73ebf9dcb14dd5b5f83c4d43fae43b83"
    ):
        raise ValueError("Expected the R18 archived R10 baseline")
    args.output.mkdir(parents=True, exist_ok=False)
    spec = importlib.util.spec_from_file_location(
        "vehicle_dynamics_toolkit.r10", args.r10
    )
    old = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = old
    spec.loader.exec_module(old)
    run_audi(old, args.audi, args.output)
    run_ioniq(old, args.kit, args.output)


if __name__ == "__main__":
    main()
