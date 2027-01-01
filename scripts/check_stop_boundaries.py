"""One-step stop regression for the Python, native and FMI reference plants."""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import platform
import subprocess
import sys
from fractions import Fraction
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from vehicle_dynamics_toolkit.fmu_driver import FMUPlant
from vehicle_dynamics_toolkit.simulation import DriverInput, DynamicsModel

MODES = {
    "off": ["-O2", "-ffp-contract=off"],
    "fast": ["-O3", "-march=native", "-ffp-contract=fast"],
}
FIELDS = ("vx", "gear", "engine_rpm")


def deceleration(speed, brake):
    # Reference sedan, no drive. Round the individual forces to binary64.
    rolling = 0.015 * 1500 * 9.8
    drag = 0.5 * 1.225 * 0.30 * 2.2 * speed**2
    braking = brake * 1500 * 9.8 * 0.8
    return (rolling + drag + braking) / 1500


def cases():
    for index, dt in enumerate((1 / 16, 1 / 32, 1 / 64, 1 / 128, 0.01, 0.001)):
        for percent in range(1, 101):
            brake = percent / 100
            edge = 1.0
            for _ in range(12):
                edge = deceleration(edge, brake) * dt
            for side, speed in enumerate((math.nextafter(edge, 0), edge, math.nextafter(edge, math.inf))):
                yield (f"edge{index}_{percent}_{side}", 1, dt, speed, 0, brake, 0)


def expected(dt, speed, brake):
    # Exact impulse from the binary inputs, including non-dyadic decimal steps.
    residual = Fraction(speed) - Fraction(deceleration(speed, brake)) * Fraction(dt)
    return (max(0.0, float(residual)), int(residual > 0), 800 if residual > 0 else 0)


def build(directory, compiler, flags):
    native = ROOT / "src/vehicle_dynamics_toolkit/native"
    ros = ROOT / "ros2_ws/src/vehicle_dynamics_node"
    runner = directory / ("runner.exe" if os.name == "nt" else "runner")
    library = directory / ("ecu_fmu.dll" if os.name == "nt" else "ecu_fmu.so")
    prefix = [compiler]
    if Path(compiler).stem.lower() == "zig":
        prefix.append("c++")
    version = subprocess.check_output([*prefix, "--version"], text=True).splitlines()[0]
    cmd = [*prefix, "-std=c++17", *flags, "-I", native]
    subprocess.run([*cmd, "-I", ros / "include", ros / "src/dynamics_runner.cpp", "-o", runner], check=True)
    shared = ["-shared"] if os.name == "nt" else ["-shared", "-fPIC"]
    subprocess.run([*cmd, *shared, native / "ecu_fmu.cpp", "-o", library], check=True)
    return version, runner, library


def check(rows, records, plant):
    failures = {"python": 0, "cpp": 0, "fmi": 0}
    examples = []
    for row, record in zip(rows, records, strict=True):
        name, step, dt, speed, throttle, brake, steer = row
        if record["case"] != name or int(record["step"]) != step:
            raise ValueError(f"Unexpected native sample for {name}")
        truth = expected(dt, speed, brake)
        plant.initialize(speed)
        states = {
            "python": DynamicsModel(initial_vx=speed).step(dt, throttle, brake, steer),
            "cpp": record,
            "fmi": plant.step(dt, DriverInput(throttle, brake, steer)),
        }
        for adapter, state in states.items():
            actual = tuple(float(state[key]) for key in FIELDS)
            if not all(map(math.isfinite, actual)):
                raise ValueError(f"Non-finite {adapter} output for {name}")
            if actual != truth:
                failures[adapter] += 1
                if len(examples) < 12:
                    examples.append({"adapter": adapter, "case": name, "expected": truth, "actual": actual})
    return {"passed": not any(failures.values()), "failed_cases": failures, "examples": examples}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", default=os.environ.get("CXX", "c++"))
    parser.add_argument("--mode", choices=MODES, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    directory = args.output.resolve()
    directory.mkdir(parents=True, exist_ok=True)
    flags = MODES[args.mode]
    version, runner, library = build(directory, args.compiler, flags)
    rows = list(cases())
    inputs, outputs = directory / "inputs.csv", directory / "native.csv"
    with inputs.open("w", newline="", encoding="utf8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("case", "step", "dt", "initial_vx", "throttle", "brake", "steer"))
        writer.writerows(rows)
    subprocess.run([runner, inputs, outputs], check=True)
    with outputs.open(newline="", encoding="utf8") as stream, FMUPlant(library) as plant:
        report = check(rows, csv.DictReader(stream), plant)
    report.update(compiler=version, flags=flags, platform=platform.platform(),
                  python=platform.python_version(), cases=len(rows), fields=FIELDS)
    text = json.dumps(report, indent=2, allow_nan=False)
    (directory / "report.json").write_text(text, encoding="utf8")
    print(text)
    return int(not report["passed"])


if __name__ == "__main__":
    raise SystemExit(main())
