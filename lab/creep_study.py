"""Confirm a single frozen rolling-creep correction against all earlier maps."""

import argparse
import itertools
import json
from dataclasses import replace
from pathlib import Path

import numpy as np

from .a2d2 import PUBLISHED, write_json
from .creep import BASE, RESPONSE, Coupling, train
from .launch import Shape, replay_demand, roll
from .launch_response import CAR, PREVIOUS, read_drive
from .launch_study import summarize
from .road_test import STEPS, TEST_RUNS, PedalMap, replay

FROZEN = PREVIOUS.with_name("creep-map.json")


def groups(rows, versions):
    stats = summarize(rows, versions)
    for name in ("light", "entered_low", "stayed_fast"):
        subset = [r for r in rows if r[name]]
        if subset:
            stats[name] = summarize(subset, versions)["all"]
    return stats


def gate(stats):
    fast = stats["faster"]
    return {
        "low_peak": stats["low"]["coupled"]["peak_mps"] <= 1,
        "low_rmse": stats["low"]["coupled"]["rmse_mps"] <= 0.3,
        **{
            f"faster_{k}_vs_{name}": fast["coupled"][k] <= fast[name][k]
            for k in ("peak_mps", "rmse_mps")
            for name in ("baseline", "previous", "response")
        },
    }


def torque_changes(trace, model):
    """Partition the change in the correction at fixed recorded states, without replay."""
    x = np.genfromtxt(trace, delimiter=",", names=True)
    shape = Coupling(**model["shape"])
    if np.any(x["pedal_pct"]):
        return []

    # The first second also flushes the base map's 35 samples of pedal history.
    def torque(i, j):
        v = x["coupled_mps"][i - 1]
        w = shape.basis(v, x["pressure_bar"][j], 0, x["mean_bar"][j])
        return float(w * model["gain"] * CAR.mass * CAR.wheel_radius)

    result = []
    indices = [int(np.argmin(abs(x["end_s"] - t))) for t in (2, 3.6, 4.58)]
    for i, j in itertools.pairwise(indices):
        # Average the two possible substitution orders to share the interaction.
        start, end = torque(i, i), torque(j, j)
        np.testing.assert_allclose(
            [start, end], x["retained_wheel_Nm"][[i, j]], atol=1e-8, rtol=0
        )
        speed = 0.5 * ((torque(j, i) - start) + (end - torque(i, j)))
        result.append(
            {
                "from_s": float(x["end_s"][i]),
                "to_s": float(x["end_s"][j]),
                "from_Nm": start,
                "to_Nm": end,
                "speed_Nm": speed,
                "pressure_and_history_Nm": end - start - speed,
            }
        )
    return result


def diagnose(out, model):
    trace = out / f"{TEST_RUNS[0]}-window11.csv"
    write_json(out / "window11-torque.json", torque_changes(trace, model))


def evaluate(cache, out):
    out.mkdir(parents=True, exist_ok=True)
    model = json.loads(FROZEN.read_text())
    if model["base"] != BASE:
        raise ValueError("Response map changed")
    shape = Coupling(**model["shape"])
    weights = np.r_[BASE["coefficients"], model["gain"]]
    old = json.loads(PREVIOUS.read_text())
    published = json.loads(PUBLISHED.read_text())
    original = PedalMap(**published["pedal_map"])
    report = {"model": model, "recordings": {}, "examples": {}}
    rows = []
    for key in TEST_RUNS:
        d, a = read_drive(cache, key)
        u = RESPONSE.inputs(d, a)
        model_inputs = shape.prepare(u)
        baseline = replay(d, original.controls(d))
        measured = baseline.measured[:, :, 0]
        predictions = {
            "baseline": baseline.predicted[:, :, 0],
            "previous": roll(
                d, Shape(**old["shape"]), np.array(old["coefficients"])
            ).predicted[:, :, 0],
            "response": replay_demand(
                d, lambda i, v, inputs=u: inputs.request(i, v, weights[:-1])
            ).predicted[:, :, 0],
            "coupled": replay_demand(
                d, lambda i, v, inputs=model_inputs: inputs.request(i, v, weights)
            ).predicted[:, :, 0],
        }
        instant = replace(shape, memory=1).prepare(u)
        predictions["instant_pressure"] = replay_demand(
            d, lambda i, v, inputs=instant: inputs.request(i, v, weights)
        ).predicted[:, :, 0]
        versions = list(predictions)
        section = []
        for j, y in enumerate(measured):
            i = j * STEPS
            sl = slice(i, i + STEPS)
            initial = float(d.observed[i, 0])
            fast = initial >= 5
            stayed = fast and np.all(predictions["response"][j, :-1] >= 5)
            if stayed:
                np.testing.assert_array_equal(
                    predictions["coupled"][j], predictions["response"][j]
                )
            b = u.pressure[sl]
            light = (b >= 2) & (b < 5) & (d.pedal[sl] == 0)
            section.append(
                {
                    "key": key,
                    "initial": initial,
                    "max": float(y.max()),
                    "window": j + 1,
                    "light": initial < 5 and int(light.sum()) >= 20,
                    "entered_low": bool(fast and not stayed),
                    "stayed_fast": bool(stayed),
                    **{k: x[j] - y for k, x in predictions.items()},
                }
            )
        rows.extend(section)
        stats = groups(section, versions)
        report["recordings"][key] = stats
        ref = published["results"][key]["metrics"]["vx"]
        np.testing.assert_allclose(
            [stats["all"]["baseline"][k] for k in ("peak_mps", "rmse_mps")],
            [ref["max_abs_error"], ref["rmse"]],
            rtol=0,
            atol=1e-8,
        )
        examples = {
            stats[g]["coupled"]["worst"][1]
            for g in ("low", "light", "faster", "launch")
            if g in stats
        }
        examples.add(stats["low"]["response"]["worst"][1])
        if key == TEST_RUNS[0]:
            examples.add(11)
        for w in sorted(examples):
            j = w - 1
            i = j * STEPS
            sl = slice(i, i + STEPS)
            t = (d.time_us[i : i + STEPS + 1] - d.time_us[i]) * 1e-6
            v = np.r_[section[j]["initial"], predictions["coupled"][j, :-1]]
            delta = model_inputs.basis(sl, v) * model["gain"]
            torque = delta * CAR.mass * CAR.wheel_radius
            report["examples"][f"{key}/{w}"] = summarize([section[j]], versions)["all"]
            np.savetxt(
                out / f"{key}-window{w}.csv",
                np.column_stack(
                    (
                        t[:-1],
                        t[1:],
                        100 * d.pedal[sl],
                        u.pressure[sl],
                        model_inputs.history[sl],
                        torque,
                        measured[j],
                        *[x[j] for x in predictions.values()],
                    )
                ),
                delimiter=",",
                comments="",
                header="start_s,end_s,pedal_pct,pressure_bar,mean_bar,retained_wheel_Nm,observed_mps,"
                + ",".join(k + "_mps" for k in versions),
            )
        print(key, flush=True)
    report["pooled"] = groups(rows, versions)
    report["checks"] = gate(report["pooled"])
    report["passed"] = all(report["checks"].values())
    write_json(out / "comparison.json", report)
    diagnose(out, model)
    print(report["checks"])
    for k, r in report["pooled"].items():
        print(
            k,
            r["n"],
            [
                (v, round(r[v]["peak_mps"], 4), round(r[v]["rmse_mps"], 4))
                for v in versions[2:]
            ],
            r["coupled"]["worst"],
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase", choices=["train", "evaluate"])
    parser.add_argument("--cache", type=Path, default=Path("build/a2d2"))
    parser.add_argument("--output", type=Path, default=Path("build/creep-study"))
    args = parser.parse_args()
    (train if args.phase == "train" else evaluate)(args.cache, args.output)
