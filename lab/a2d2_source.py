"""Read eight raw signals from pinned Audi A2D2 bus archives, without extraction."""

from __future__ import annotations

import hashlib
import json
import os
import tarfile
from pathlib import Path
from tempfile import NamedTemporaryFile
from urllib.request import urlopen

import numpy as np

ARCHIVES: dict[str, str] = {
    "20180810150607": "2f8f33caf40c170baaa59b326beb682295d2cc6701393ef63aa66fbba8b46ec6",
    "20190401121727": "a6f53677c41fb1cc1ca6b2b150f89b856c80640033eebfcc5811f9afae70f6d6",
    "20190401145936": "ca7d15550dc84c14e70ac0102f0cca9dc5cfbcb849ea2ae386af39f7794081c0",
}
BASE_URL = "https://aev-autonomous-driving-dataset.s3.eu-central-1.amazonaws.com"
# These are the exact unit tokens used by the source.
UNITS = {
    "steering_angle_calculated": "Unit_DegreOfArc",
    "steering_angle_calculated_sign": None,
    "accelerator_pedal": "Unit_PerCent",
    "brake_pressure": "Unit_Bar",
    "vehicle_speed": "Unit_KiloMeterPerHour",
    "angular_velocity_omega_z": "Unit_DegreOfArcPerSecon",
    "acceleration_x": "Unit_MeterPerSeconSquar",
    "acceleration_y": "Unit_MeterPerSeconSquar",
}


def _verify(path: Path, expected: str) -> None:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    if digest.hexdigest() != expected:
        raise ValueError(
            f"SHA-256 mismatch for {path}. Expected {expected}, got {digest.hexdigest()}"
        )


def _download(path: Path, expected: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    # Keep the destination absent until the entire download has been verified.
    with NamedTemporaryFile(dir=path.parent, suffix=".part", delete=False) as out:
        temporary = Path(out.name)
    try:
        with (
            urlopen(f"{BASE_URL}/{path.name}", timeout=180) as response,
            temporary.open("wb") as output,
        ):
            for block in iter(lambda: response.read(1024 * 1024), b""):
                output.write(block)
                if output.tell() > 200 * 1024 * 1024:
                    raise ValueError(f"Unexpected archive size for {path.name}")
        _verify(temporary, expected)
        # Windows rename fails if a concurrent download has already arrived.
        # POSIX rename can overwrite, so publish via an exclusive link there.
        if os.name == "nt":
            temporary.rename(path)
        else:
            os.link(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)


def _signal(raw: bytes, name: str, unit: str | None) -> np.ndarray:
    # The three hash-pinned files use flat signal records containing only unit
    # and numeric pairs. Decode just the selected object, never the entire log.
    label = f'"{name}"'.encode()
    pos = raw.find(label)
    if pos == -1:
        raise ValueError(f"Missing signal {name}")
    start = raw.index(b"{", pos)
    record = json.loads(raw[start : raw.index(b"}", start) + 1])
    if "unit" not in record or record["unit"] != unit:
        raise ValueError(f"Unexpected unit for {name}, expected {unit!r}")
    values = np.asarray(record.get("values"), dtype=np.float64)
    if values.ndim != 2 or values.shape[1] != 2 or len(values) < 2:
        raise ValueError(f"Expected timestamp/value pairs for {name}")
    if not np.isfinite(values).all():
        raise ValueError(f"Non-finite samples for {name}")
    times = values[:, 0]
    if not (times == np.floor(times)).all() or not (np.diff(times) > 0).all():
        raise ValueError(
            f"Expected strictly increasing integer microseconds for {name}"
        )
    return values


def load_recording(
    directory: Path, key: str, *, download: bool = False, include_pitch: bool = False
) -> dict[str, np.ndarray]:
    """Return raw float64 pairs in native units, preserving each signal's own clock."""
    if key not in ARCHIVES:
        raise ValueError(f"Unknown A2D2 recording {key!r}")
    path = directory / f"camera_lidar-{key}_bus_signals.tar"
    if path.exists():
        _verify(path, ARCHIVES[key])
    elif download:
        _download(path, ARCHIVES[key])
    else:
        raise FileNotFoundError(
            f"Missing {path}. Supply the archive or set download=True."
        )
    target = f"camera_lidar/{key[:8]}_{key[8:]}/bus/{key}_bus_signals.json"
    with tarfile.open(path, "r:") as archive:
        matches = [m for m in archive if m.name.removeprefix("./") == target]
        if len(matches) != 1 or not matches[0].isfile():
            raise ValueError(f"Expected exactly one regular file named {target}")
        source = archive.extractfile(matches[0])
        if source is None:
            raise ValueError(f"Cannot read {target}")
        with source:
            raw = source.read()
    units = UNITS.copy()
    if include_pitch:
        units["pitch_angle"] = "Unit_DegreOfArc"
    return {name: _signal(raw, name, unit) for name, unit in units.items()}
