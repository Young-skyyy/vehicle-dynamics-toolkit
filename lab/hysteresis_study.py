"""Compare rolling and stationary branches with identical held-out inputs."""

import argparse
import json
from dataclasses import replace
from pathlib import Path

import numpy as np

from .a2d2 import write_json
from .creep import BASE, RESPONSE
from .creep_study import groups
from .hysteresis import MAP, PARENT, Rule, Transition, events, train
from .launch import replay_demand
from .launch_response import CAR, PREVIOUS, read_drive
from .road_test import STEPS, TEST_RUNS

FROZEN = PREVIOUS.with_name("hysteresis.json")
# Pooled faster speed (RMSE, peak) from lab.creep_study, never used for fitting.
REFERENCES = {
    "baseline": (0.33822158240896744, 3.066536927477843),
    "previous": (0.3888257152665037, 1.2320731573723185),
    "response": (0.38379795106062037, 1.3962657202505548),
    "coupled": (0.38339176945124687, 1.3962657202505548),
}


def predict(d, x, rule, weights):
    model = Transition(x, rule)
    log = np.zeros((len(d.time_us), 3))

    def request(i, v):
        if i % STEPS == 0:
            model.rolling = None
        demand = model.request(i, v, weights)
        log[i] = model.rolling, model.locked, model.extra * CAR.mass * CAR.wheel_radius
        return demand

    return replay_demand(d, request).predicted[:, :, 0], log


def checks(stats):
    fast = stats["faster"]
    return {
        "peak": stats["low"]["full"]["peak_mps"] <= 1,
        "rmse": stats["low"]["full"]["rmse_mps"] <= 0.3,
        **{
            f"{name}_{metric}": fast["full"][metric] <= value
            for name, pair in REFERENCES.items()
            for metric, value in zip(("rmse_mps", "peak_mps"), pair, strict=True)
        },
    }


def verify_transitions(d, y, before, full, log, out, key):
    initial = d.observed[: len(y) * STEPS : STEPS, 0]
    fast = initial >= 5
    mismatch = full[fast] != before[fast]
    report = {
        "faster_samples": int(mismatch.size),
        "changed_samples": int(mismatch.sum()),
        "events": [],
    }
    for j in np.flatnonzero(initial < 5):
        i = j * STEPS
        sl = slice(i, i + STEPS)
        t = (d.time_us[i + 1 : i + STEPS + 1] - d.time_us[i]) * 1e-6
        if initial[j] == 0:
            masks = [z[j] >= 0.1 for z in (y, before, full)]
            kind = "launch"
        elif initial[j] >= 0.5:
            masks = [z[j] <= 0.05 for z in (y, before, full)]
            kind = "stop"
        else:
            continue
        times = [float(t[m.argmax()]) if m.any() else None for m in masks]
        if all(v is None for v in times):
            continue
        report["events"].append(
            {
                "window": int(j + 1),
                "kind": kind,
                "observed_s": times[0],
                "coupled_s": times[1],
                "full_s": times[2],
            }
        )
        if kind == "launch" and times[0] is not None and times[2] is None:
            np.savetxt(
                out / f"{key}-missed-launch{j + 1}.csv",
                np.column_stack(
                    (
                        t,
                        d.pressure_bar[sl],
                        d.pedal[sl] * 100,
                        log[sl, 1],
                        y[j],
                        before[j],
                        full[j],
                    )
                ),
                delimiter=",",
                comments="",
                header="end_s,pressure_bar,pedal_pct,locked,observed_mps,coupled_mps,full_mps",
            )
    return report


def evaluate(cache, out):
    model = json.loads(FROZEN.read_text())
    if model["parent"] != PARENT:
        raise ValueError("Unexpected parent")
    rule = Rule(**model["rule"])
    weights = np.r_[BASE["coefficients"], PARENT["gain"]]
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    report = {"model": model, "recordings": {}, "examples": {}}
    for key in TEST_RUNS:
        d, a = read_drive(cache, key)
        u = RESPONSE.inputs(d, a)
        x = MAP.prepare(u)

        def original(i, v, x=x):
            return x.request(i, v, weights)

        parent = replay_demand(d, original)
        y = parent.measured[:, :, 0]
        full, log = predict(d, x, rule, weights)
        predictions = {
            "coupled": parent.predicted[:, :, 0],
            "full": full,
            "rolling_only": predict(d, x, replace(rule, wait=0), weights)[0],
            "release_only": predict(
                d, x, replace(rule, retained=0, disconnect=False), weights
            )[0],
        }
        report.setdefault("audit", {})[key] = verify_transitions(
            d, y, predictions["coupled"], full, log, out, key
        )
        versions = list(predictions)
        section = []
        for j, target in enumerate(y):
            i = j * STEPS
            sl = slice(i, i + STEPS)
            initial = float(d.observed[i, 0])
            fast = initial >= 5
            stayed = bool(fast and np.all(predictions["coupled"][j, :-1] >= 5))
            if stayed:
                np.testing.assert_array_equal(full[j], predictions["coupled"][j])
            b = u.pressure[sl]
            light = (b >= 2) & (b < 5) & (d.pedal[sl] == 0)
            section.append(
                {
                    "key": key,
                    "window": j + 1,
                    "initial": initial,
                    "max": float(target.max()),
                    "stayed_fast": stayed,
                    "entered_low": fast and not stayed,
                    "light": initial < 5 and light.sum() >= 20,
                    "time": (d.time_us[i + 1 : i + STEPS + 1] - d.time_us[i]) * 1e-6,
                    "target": target,
                    **{k: pred[j] - target for k, pred in predictions.items()},
                }
            )
        rows.extend(section)
        stats = groups(section, versions)
        report["recordings"][key] = stats
        examples = {
            stats[k]["full"]["worst"][1]
            for k in ("low", "launch", "light", "faster")
            if k in stats
        }
        examples.update([11, 96] if key == TEST_RUNS[0] else [113])
        for w in sorted(examples):
            j = w - 1
            i = j * STEPS
            sl = slice(i, i + STEPS)
            t = (d.time_us[i : i + STEPS + 1] - d.time_us[i]) * 1e-6
            report["examples"][f"{key}/{w}"] = groups([section[j]], versions)["all"]
            np.savetxt(
                out / f"{key}-window{w}.csv",
                np.column_stack(
                    (
                        t[:-1],
                        t[1:],
                        d.pedal[sl] * 100,
                        u.pressure[sl],
                        log[sl],
                        y[j],
                        *[p[j] for p in predictions.values()],
                    )
                ),
                delimiter=",",
                comments="",
                header="start_s,end_s,pedal_pct,pressure_bar,rolling,locked,rolling_delta_Nm,observed_mps,"
                + ",".join(k + "_mps" for k in versions),
            )
        print(key, flush=True)
    stats = groups(rows, versions)
    report["pooled"] = stats
    np.testing.assert_allclose(
        [stats["faster"]["coupled"][m] for m in ("rmse_mps", "peak_mps")],
        REFERENCES["coupled"],
        rtol=0,
        atol=1e-10,
    )
    low = [r for r in rows if r["initial"] < 5]

    def stack(k):
        return np.stack([r[k] for r in low])

    report["events"] = {
        k: events(
            stack("target"), stack("target") + stack(k), stack("time"), stack("initial")
        )
        for k in versions
    }
    report["checks"] = checks(stats)
    report["passed"] = all(report["checks"].values())
    write_json(out / "comparison.json", report)
    for k, r in stats.items():
        print(
            k,
            r["n"],
            [
                (round(r[v]["peak_mps"], 6), round(r[v]["rmse_mps"], 6))
                for v in versions
            ],
            r["full"]["worst"],
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase", choices=["train", "evaluate"])
    parser.add_argument("--cache", type=Path, default=Path("build/a2d2"))
    parser.add_argument("--output", type=Path, default=Path("build/hysteresis"))
    args = parser.parse_args()
    (train if args.phase == "train" else evaluate)(args.cache, args.output)
