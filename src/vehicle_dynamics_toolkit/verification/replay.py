"""Open-loop replay of interval commands through an explicitly selected plant."""

from __future__ import annotations

import csv
import json
import math
import re
from itertools import pairwise
from pathlib import Path

from ..planar import PlanarConfig, WheelForces
from ..simulation import DriverInput, DynamicsModel
from ..vehicle import Vehicle


def replay(model: DynamicsModel, intervals):
    """Advance a supplied model once per (end time in seconds, DriverInput or WheelForces).

    Each row describes the preceding hold. No resampling, steering conversion,
    pedal fitting, or reset from observations occurs between rows.
    """
    for end, command in intervals:
        dt = end - model.state.t
        if not 0 < dt <= 0.1 + 1e-12:
            raise ValueError("replay times must increase by at most 0.1 s")
        state = model.step_input(min(dt, 0.1), command)
        record = model.last_planar_step
        if record is None:
            state["plant"] = "legacy"
        else:
            e = record.end
            state.update(plant="planar", front_normal=e.front.normal, rear_normal=e.rear.normal,
                         front_x=e.front.body_x, front_y=e.front.body_y,
                         rear_x=e.rear.body_x, rear_y=e.rear.body_y, moment=e.moment,
                         resistance=e.resistance, impulse_x=record.impulse_x, impulse_y=record.impulse_y,
                         angular_impulse=record.angular_impulse, work=record.work)
        if isinstance(command, WheelForces):
            state.update(front_fx_n=command.front_fx_n, rear_fx_n=command.rear_fx_n)
        yield state


def _commands(stream):
    reader = csv.DictReader(stream)
    names = reader.fieldnames or []
    if len(set(names)) != len(names):
        raise ValueError("duplicate command columns")
    force = {"front_fx_n", "rear_fx_n"}
    if force.intersection(names):
        if {"throttle", "brake"}.intersection(names) or not force.issubset(names):
            raise ValueError("provide both axle forces without pedal columns")
        fields = ("t", "front_fx_n", "rear_fx_n", "steer")
        # Extra measurements (e.g. Fy or drag) cannot be honored by this
        # longitudinal-only adapter. Do not silently substitute modeled values.
        if set(names) != set(fields):
            raise ValueError("wheel force CSV requires exactly " + ",".join(fields))
        command = WheelForces
    else:
        fields = ("t", "throttle", "brake", "steer")
        command = DriverInput
    if not set(fields).issubset(names):
        raise ValueError("expected " + ",".join(fields) + " columns")
    for row in reader:
        if command is WheelForces and None in row:
            raise ValueError(f"extra wheel force values at line {reader.line_num}")
        try:
            end, first, second, angle = (float(row[key]) for key in fields)
            yield end, command(first, second, angle)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"invalid command at line {reader.line_num}") from exc


def _paired_vehicle(config):
    """Explicit vehicle and road loads for measured holds."""
    if set(config) != {"plant", "initial", "vehicle", "planar"}:
        raise ValueError("paired vehicle requires planar mu")
    params = config["vehicle"]
    planar = config["planar"]
    if (
        not isinstance(params, dict)
        or not {"drag_coeff", "rolling_coeff"} <= params.keys()
        or not isinstance(planar, dict)
        or set(planar) != {"mu"}
    ):
        raise ValueError("explicit drag_coeff, rolling_coeff and planar mu required")
    params = params.copy()
    rolling = params.pop("rolling_coeff")
    if any(
        type(v) not in (int, float) or not math.isfinite(v) or v < 0
        for v in (rolling, planar["mu"])
    ):
        raise ValueError("invalid rolling_coeff or mu")
    try:
        if "torque_curve" in params:
            curve = params["torque_curve"]
            if not isinstance(curve, dict):
                raise ValueError("expected torque map keyed by rpm")
            params["torque_curve"] = {float(k): v for k, v in curve.items()}
            if len(params["torque_curve"]) != len(curve):
                raise ValueError("duplicate rpm")
        car = Vehicle(**params)
    except TypeError as exc:
        raise ValueError("invalid vehicle parameters") from exc
    car.rolling_coeff = rolling
    return car, PlanarConfig(**planar)


def _paired_yaw(controls, config, output):
    """One speed-conditioned window. Each sample starts a hold except the last."""
    initial = config.get("initial")
    if (
        not {"plant", "initial"} <= config.keys()
        or not isinstance(initial, dict)
        or set(initial) != {"vy"}
        or type(initial["vy"]) not in (int, float)
        or not math.isfinite(initial["vy"])
    ):
        raise ValueError("paired-yaw requires an explicit finite initial vy")
    explicit = "vehicle" in config
    if explicit:
        car, planar = _paired_vehicle(config)
        fields = ("dt", "vx", "steer", "yaw_rate", "throttle", "brake")
    else:
        if "planar" in config:
            raise ValueError("paired planar options require a vehicle")
        car, planar = None, PlanarConfig()
        fields = ("t", "vx", "steer", "yaw_rate")
    samples = []
    with controls.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.reader(stream)
        if tuple(next(reader, ())) != fields:
            raise ValueError("paired-yaw expects " + ",".join(fields))
        for row in reader:
            try:
                if len(row) != len(fields):
                    raise ValueError
                t, vx, steer, yaw = map(float, row[:4])
                command = DriverInput(*map(float, row[4:]), steer=steer)
                if (
                    not all(map(math.isfinite, (t, vx, steer, yaw)))
                    or vx < (0 if explicit else 2)
                    or abs(steer) > 0.7
                    or t < 0
                ):
                    raise ValueError
            except ValueError as exc:
                raise ValueError(
                    f"invalid paired-yaw sample at line {reader.line_num}"
                ) from exc
            samples.append((t, vx, command, yaw))
    if len(samples) < 2:
        raise ValueError("paired-yaw requires at least two samples")

    start, speed, _, rate = samples[0]
    if explicit:
        if samples[-1][0] != 0:
            raise ValueError("last dt must be zero")
        start = 0.0
    models = {
        "legacy": DynamicsModel(car, initial_vx=speed),
        "planar": DynamicsModel(car, initial_vx=speed, planar=planar),
    }
    for model in models.values():
        if not explicit:
            model.vehicle.cd = model.vehicle.rolling_coeff = 0.0
        model.state.t, model.state.vy, model.state.yaw_rate = start, initial["vy"], rate

    rows = []
    for current, following in pairwise(samples):
        begin, vx, command, _ = current
        end, _, _, target = following
        if explicit:
            if not 0 < begin <= 0.1:
                raise ValueError("hold dt must be in (0, 0.1] seconds")
            end = models["legacy"].state.t + begin
        elif not 0 < end - begin <= 0.1 + 1e-12:
            raise ValueError("paired-yaw timestamps must increase by at most 0.1 s")
        row = {"t": end, "reference": target}
        for name, model in models.items():
            model.state.vx = vx
            # Preserve the exact hold duration even near a substep boundary.
            state = (
                model.step_input(begin, command)
                if explicit
                else next(replay(model, [(end, command)]))
            )
            row[name] = state["yaw_rate"]
        rows.append(row)
    scores = {}
    for name in models:
        errors = [row[name] - row["reference"] for row in rows]
        scores[name] = {
            "rmse": math.hypot(*errors) / math.sqrt(len(rows)),
            "peak_abs": max(map(abs, errors)),
        }
    result = {
        "mode": "speed-conditioned yaw",
        "unit": "rad/s",
        "points": len(rows),
        "scores": scores,
        "samples": rows,
    }
    payload = json.dumps(result, allow_nan=False, indent=2)
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("x", encoding="utf-8") as stream:
        stream.write(payload + "\n")


def replay_csv(controls: Path, config: dict, output: Path) -> None:
    """Reference sedan adapter. Use replay() directly for a specific vehicle."""
    if isinstance(config, dict) and config.get("plant") == "paired-yaw":
        return _paired_yaw(controls, config, output)
    if not isinstance(config, dict) or set(config) - {"plant", "initial", "planar"}:
        raise ValueError("expected plant, initial and optional planar configuration")
    plant, initial = config.get("plant"), config.get("initial")
    if plant not in ("legacy", "planar") or (plant == "legacy" and "planar" in config):
        raise ValueError("choose legacy without planar options or planar")
    if not isinstance(initial, dict) or not {"vx", "vy", "yaw_rate"} <= initial.keys():
        raise ValueError("explicit initial vx, vy, yaw_rate required")
    if initial.keys() - {"vx", "vy", "yaw_rate", "heading", "position_x", "position_y", "t"}:
        raise ValueError("unknown initial state field")
    if any(type(v) not in (float, int) or not math.isfinite(v) for v in initial.values()):
        raise ValueError("finite initial values required")
    if initial.get("t", 0) < 0:
        raise ValueError("negative initial timestamp")
    try:
        planar = PlanarConfig(**config.get("planar", {})) if plant == "planar" else None
    except TypeError as exc:
        raise ValueError("invalid planar configuration") from exc
    model = DynamicsModel(initial_vx=initial["vx"], planar=planar)
    for name, value in initial.items():
        setattr(model.state, name, value)
    with controls.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(replay(model, _commands(stream)))
    if not rows:
        raise ValueError("empty control sequence")
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def _unique_keys(items):
    result = {}
    for key, value in items:
        if key in result:
            raise ValueError(f"duplicate JSON key: {key}")
        result[key] = value
    return result


def _window_files(manifest):
    if manifest.is_symlink() or not manifest.is_file():
        raise ValueError("expected a regular manifest file")
    root = manifest.parent.resolve(strict=True)
    records = json.loads(
        manifest.read_text(encoding="utf8"), object_pairs_hook=_unique_keys
    )
    if not isinstance(records, dict) or not records:
        raise ValueError("expected a nonempty recording manifest")
    seen = set()
    for name, record in records.items():
        if not isinstance(record, dict) or not isinstance(record.get("windows"), list) or not name:
            raise ValueError(f"{name}: expected a windows list")
        windows = record["windows"]
        if "samples" in record:
            samples, excluded = record["samples"], record.get("excluded", {})
            if (
                type(samples) is not int
                or samples < 1
                or not isinstance(excluded, dict)
            ):
                raise ValueError(f"{name}: invalid export counts")
            count = (samples - 1) // 250
            if len(windows) + len(excluded) != count:
                raise ValueError(f"{name}: missing or extra windows")
            expected = {str(i) for i in range(count)}
            for stem in windows:
                if not isinstance(stem, str) or stem.rpartition("-")[2] not in expected:
                    raise ValueError(f"{name}: invalid or repeated window {stem}")
                expected.remove(stem.rpartition("-")[2])
            if expected != set(excluded):
                raise ValueError(f"{name}: inconsistent exclusions")
        for stem in windows:
            if not isinstance(stem, str) or not re.fullmatch(r"[a-zA-Z0-9_-]+", stem):
                raise ValueError(f"{name}: invalid window name {stem!r}")
            if stem.casefold() == "complete" or stem.casefold() in seen:
                raise ValueError(f"duplicate window: {stem}")
            seen.add(stem.casefold())
            controls, config = (root / (stem + suffix) for suffix in (".csv", ".json"))
            for path in (controls, config):
                if (
                    path.is_symlink()
                    or not path.is_file()
                    or path.resolve().parent != root
                ):
                    raise ValueError(f"missing or unsafe window file: {path.name}")
            yield stem, controls, config, "samples" in record


def replay_manifest(manifest: Path, output: Path) -> None:
    """Run a local paired export. Only completed batches have complete.json."""
    windows = list(_window_files(manifest))
    if not windows:
        raise ValueError("manifest contains no replayable windows")
    output.mkdir(parents=True, exist_ok=False)
    completed = []
    for stem, controls, config, exported in windows:
        try:
            settings = json.loads(
                config.read_text(encoding="utf8"), object_pairs_hook=_unique_keys
            )
            if not isinstance(settings, dict) or settings.get("plant") != "paired-yaw":
                raise ValueError("expected a paired-yaw configuration")
            if exported:
                with controls.open(encoding="utf-8-sig", newline="") as stream:
                    if sum(1 for _ in csv.reader(stream)) != 252:
                        raise ValueError("expected 251 samples plus header")
            replay_csv(controls, settings, output / (stem + ".json"))
        except (ValueError, OSError, ArithmeticError, TypeError, csv.Error) as exc:
            raise ValueError(f"{stem}: {exc}") from exc
        completed.append(stem)
    with (output / "complete.json").open("x", encoding="utf8") as stream:
        json.dump({"windows": completed}, stream)
