"""Evaluate the frozen response and single-factor controls on the same windows."""

import argparse
import json
from dataclasses import replace
from pathlib import Path

import numpy as np

from .a2d2 import PUBLISHED, write_json
from .launch import Shape, replay_demand, roll
from .launch_response import PREVIOUS, Response, calibrate, read_drive
from .launch_study import summarize
from .road_test import STEPS, TEST_RUNS, PedalMap, replay

FROZEN = PREVIOUS.with_name("launch-response.json")


def crossing(y, t):
    hits = np.flatnonzero(y >= 0.5)
    return float(t[hits[0]]) if hits.size else None


def timing(rows, versions):
    launches = [r for r in rows if r["initial"] < 0.5 and r["max"] >= 0.5]
    result = {}
    for k in versions:
        times = [r["crossings"][k] for r in launches]
        delta = [
            t - r["crossings"]["observed"]
            for t, r in zip(times, launches, strict=True)
            if t is not None
        ]
        result[k] = {
            "launches": len(times),
            "misses": times.count(None),
            "mae_s": float(np.mean(np.abs(delta))) if delta else None,
            "early": sum(x < 0 for x in delta),
            "false_starts": sum(
                r["initial"] < 0.5 and r["max"] < 0.5 and r["crossings"][k] is not None
                for r in rows
            ),
        }
    return result


def assess(report):
    pooled = report["pooled"]
    fast = pooled["faster"]
    checks = {
        "low_peak_at_most_1": pooled["low"]["response"]["peak_mps"] <= 1,
        "low_pooled_rmse_at_most_0.3": pooled["low"]["response"]["rmse_mps"] <= 0.3,
        **{
            f"faster_{metric}_vs_{name}": fast["response"][metric] <= fast[name][metric]
            for name in ("baseline", "previous")
            for metric in ("peak_mps", "rmse_mps")
        },
    }
    pairs = [
        x
        for x in report["launches"]
        if all(x[k] is not None for k in ("previous", "response"))
    ]
    report["paired_launches"] = {"n": len(pairs)}
    for k in ("previous", "response"):
        errors = [abs(x[k] - x["observed"]) for x in pairs]
        if errors:
            report["paired_launches"][k] = {
                "mae_s": float(np.mean(errors)),
                "median_abs_s": float(np.median(errors)),
            }
    report["checks"] = checks
    report["passed"] = all(checks.values())


def evaluate(cache, out):
    model = json.loads((out / "frozen.json").read_text())
    if model != json.loads(FROZEN.read_text()):
        raise ValueError("Use the checked-in frozen response for confirmation")
    s = Response(**model["response"])
    coef = np.array(model["coefficients"])
    old = json.loads(PREVIOUS.read_text())
    published = json.loads(PUBLISHED.read_text())
    baseline = PedalMap(**published["pedal_map"])
    rows = []
    report = {"model": model, "recordings": {}, "examples": {}}
    for key in TEST_RUNS:
        d, a = read_drive(cache, key)
        reference = replay(d, baseline.controls(d))
        measured = reference.measured[:, :, 0]
        predictions = {
            "baseline": reference.predicted[:, :, 0],
            "previous": roll(
                d, Shape(**old["shape"]), np.array(old["coefficients"])
            ).predicted[:, :, 0],
        }
        inputs = s.inputs(d, a)
        variants = {
            "response": inputs,
            "instant_creep": replace(s, rise=0).inputs(d, a),
            "pure_delay": replace(s, delay=s.delay + s.width // 2, width=1).inputs(
                d, a
            ),
            "instant_brake": replace(s, brake_width=1).inputs(d, a),
            "zero_pitch": replace(inputs, pitch=np.zeros_like(a)),
        }
        for name, u in variants.items():

            def request(i, v, u=u):
                return u.request(i, v, coef)

            predictions[name] = replay_demand(d, request).predicted[:, :, 0]
        versions = list(predictions)
        section = []
        for j, y in enumerate(measured):
            i = j * STEPS
            t = (d.time_us[i + 1 : i + STEPS + 1] - d.time_us[i]) * 1e-6
            section.append(
                dict(
                    key=key,
                    window=j + 1,
                    initial=float(d.observed[i, 0]),
                    max=float(y.max()),
                    crossings=dict(
                        observed=crossing(y, t),
                        **{k: crossing(x[j], t) for k, x in predictions.items()},
                    ),
                    **{k: x[j] - y for k, x in predictions.items()},
                )
            )
        rows.extend(section)
        stats = summarize(section, versions)
        report["recordings"][key] = stats
        ref = published["results"][key]["metrics"]["vx"]
        np.testing.assert_allclose(
            [stats["all"]["baseline"][k] for k in ("peak_mps", "rmse_mps")],
            [ref["max_abs_error"], ref["rmse"]],
            rtol=0,
            atol=1e-8,
        )
        examples = {
            stats[group]["response"]["worst"][1]
            for group in ("low", "launch", "faster")
        }
        examples.add(96 if key == TEST_RUNS[0] else 113)
        for w in sorted(examples):
            j = w - 1
            i = j * STEPS
            sl = slice(i, i + STEPS)
            t = (d.time_us[i : i + STEPS + 1] - d.time_us[i]) * 1e-6
            report["examples"][f"{key}/{w}"] = summarize([section[j]], versions)["all"]
            np.savetxt(
                out / f"{key}-window{w}.csv",
                np.column_stack(
                    (
                        t[:-1],
                        t[1:],
                        100 * d.pedal[sl],
                        d.pressure_bar[sl],
                        np.rad2deg(a[sl]),
                        inputs.ready[sl],
                        100 * inputs.pedal[sl],
                        measured[j],
                        *[x[j] for x in predictions.values()],
                    )
                ),
                delimiter=",",
                comments="",
                header="start_s,end_s,pedal_pct,pressure_bar,pitch_deg,creep_fraction,filtered_pedal_pct,measured_mps,"
                + ",".join(k + "_mps" for k in versions),
            )
        print(key, flush=True)
    report["pooled"] = summarize(rows, versions)
    report["timing"] = timing(rows, versions)
    report["launches"] = [
        dict(key=r["key"], window=r["window"], **r["crossings"])
        for r in rows
        if r["initial"] < 0.5 and r["max"] >= 0.5
    ]
    assess(report)
    write_json(out / "comparison.json", report)
    print(report["checks"])
    for group, stats in report["pooled"].items():
        print(
            group,
            stats["n"],
            [
                (k, round(stats[k]["peak_mps"], 3), round(stats[k]["rmse_mps"], 3))
                for k in versions[:3]
            ],
            stats["response"]["worst"],
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase", choices=["train", "evaluate"])
    parser.add_argument("--cache", type=Path, default=Path("build/a2d2"))
    parser.add_argument("--output", type=Path, default=Path("build/response-study"))
    args = parser.parse_args()
    (calibrate if args.phase == "train" else evaluate)(args.cache, args.output)
