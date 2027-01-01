"""Command-line adapters for the installed package and source-tree scripts."""

from __future__ import annotations

import argparse
import json
import subprocess
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from .control.experiment import Factory


def _configure_showcase(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--output", type=Path, default=Path("build/showcase"))
    parser.add_argument("--with-fmu", action="store_true")
    parser.add_argument("--compiler", help="C++17 compiler executable (including Zig)")
    parser.add_argument("--no-plot", action="store_true")


def _showcase(args: argparse.Namespace) -> int:
    from .showcase import run_showcase

    try:
        report = run_showcase(
            args.output,
            with_fmu=args.with_fmu,
            compiler=args.compiler,
            plot=not args.no_plot,
        )
    except (
        OSError,
        RuntimeError,
        ValueError,
        ImportError,
        subprocess.CalledProcessError,
    ) as error:
        args.output.mkdir(parents=True, exist_ok=True)
        (args.output / "report.json").write_text(
            json.dumps({"passed": False, "error": str(error)}, indent=2),
            encoding="utf-8",
        )
        print(f"FAIL: {error}")
        return 1
    print(
        f"{'PASS' if report['passed'] else 'FAIL'}: {report['samples']} samples, "
        f"{report['received_periodic_frames']} CAN frames, "
        f"{report['detected_can_gaps']} detected gap; FMU {report['fmu']}"
    )
    print(f"Evidence: {args.output.resolve()}")
    return 0 if report["passed"] else 1


def _check(args: argparse.Namespace) -> int:
    if args.command == "physics":
        from .verification.physical_validation import physics_report

        report = physics_report()
        status = "PASS" if report["passed"] else "FAIL"
        print(
            f"{status}: {report['checks']} analytical checks; real-car accuracy NOT_VALIDATED"
        )
        for result in report["results"]:
            if not result["passed"]:
                print(result)
    else:
        from .verification.trace_validation import compare_measured_trace

        try:
            metadata = json.loads(args.metadata.read_text(encoding="utf-8"))
            if not isinstance(metadata, dict):
                raise ValueError("Metadata must be a JSON object")
            report = compare_measured_trace(args.reference, args.actual, metadata)
        except (ValueError, TypeError, KeyError, OverflowError, OSError) as error:
            report = {"passed": False, "error": str(error)}
        print(json.dumps(report, indent=2))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2), encoding="utf-8")
    return 0 if report["passed"] else 1


def main(
    argv: list[str] | None = None,
    *,
    factory: Factory | None = None,
    interactive: bool = False,
) -> int:
    parser = argparse.ArgumentParser(prog="vdt", description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    experiment = commands.add_parser(
        "experiment", help="Run and check R25 paired braking experiments (JSON)"
    )
    experiment.add_argument("--config", required=True, type=Path, help="R25 experiment JSON")
    experiment.add_argument("--output", required=True, type=Path, help="New evidence directory")
    steer = commands.add_parser("steer", help="Compare lane-change controllers")
    steer.add_argument(
        "--planar", action="store_true",
        help="Use coupled dynamics with variable speed and friction limits",
    )
    steer.add_argument("--speed", type=float, choices=(6, 8, 12), default=12)
    steer.add_argument("--length", type=float, choices=(24, 30, 42), default=24)
    steer.add_argument("--gain", type=float, default=2.0)
    steer.add_argument(
        "--mode",
        choices=("ideal", "limited"),
        default="limited",
        help="Which mode to plot (the table includes both)",
    )
    view = steer.add_mutually_exclusive_group()
    view.add_argument("--save", type=Path, help="Save a plot to this path")
    view.add_argument("--show", action="store_true", help="Open the plot window")
    physics = commands.add_parser(
        "physics", help="Check the plant against analytical solutions"
    )
    physics.add_argument(
        "--output", type=Path, default=Path("build/physics/report.json")
    )
    replay = commands.add_parser(
        "replay", help="Replay controls or compare speed-conditioned yaw",
        description="Use legacy or planar for interval controls (CSV output). "
        "For paired-yaw supply t,vx,steer,yaw_rate samples and initial vy (JSON output).",
    )
    source = replay.add_mutually_exclusive_group(required=True)
    source.add_argument("--controls", type=Path)
    source.add_argument("--manifest", type=Path, help="Exported paired-yaw manifest.json")
    replay.add_argument("--config", type=Path, help="Required for --controls only")
    replay.add_argument("--output", type=Path, required=True,
                        help="New file, or new directory for --manifest")
    trace = commands.add_parser("trace", help="Compare time-aligned SI traces")
    for flag in ("--reference", "--actual", "--metadata"):
        trace.add_argument(flag, type=Path, required=True)
    trace.add_argument(
        "--output", type=Path, default=Path("build/measured/report.json")
    )
    demo = commands.add_parser(
        "showcase", help="Replay the vehicle, CAN and UDS scenario"
    )
    _configure_showcase(demo)
    args = parser.parse_args(argv)
    if args.command == "experiment":
        try:
            from .experiment import load_config, run_experiment

            report = run_experiment(load_config(args.config), args.output)
        except (ValueError, OSError, ImportError, ArithmeticError, RuntimeError) as error:
            print(json.dumps({"status": "error", "error": str(error)}))
            return 2
        print(json.dumps(report, allow_nan=False))
        return 0 if report["verification_passed"] else 1
    try:
        if args.command == "replay":
            from .verification.replay import replay_csv, replay_manifest

            if args.manifest is not None:
                if args.config is not None:
                    parser.error("--manifest uses each window's own config")
                replay_manifest(args.manifest, args.output)
                return 0
            if args.config is None:
                parser.error("--controls requires --config")

            replay_csv(args.controls, json.loads(args.config.read_text(encoding="utf-8")), args.output)
            return 0
        if args.command == "showcase":
            return _showcase(args)
        if args.command == "steer":
            from .control.experiment import LaneChange, controllers
            from .planar import PlanarConfig
            from .presentation.table import print_comparison

            path, runs = LaneChange(args.speed, args.length, args.gain).run(
                controllers if factory is None else factory,
                planar=PlanarConfig() if args.planar else None,
            )
            print_comparison(runs, args.length, planar=args.planar)
            if args.save or args.show or interactive:
                from .presentation.steering import plot

                if args.save:
                    args.save.parent.mkdir(parents=True, exist_ok=True)
                plot(path, runs[args.mode], args)
            return 0
        return _check(args)
    except (ValueError, OSError) as error:
        parser.error(str(error))
