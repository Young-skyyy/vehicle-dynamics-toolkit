"""Validate the current source separately and run the unmodified historical Audi tests."""

import argparse
import hashlib
import io
import json
import os
import subprocess
import sys
import tarfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REVISION = "cf12bbbc69e0c5b50a623492683471523f6c927e"
SNAPSHOT = "978531eb9c1a158962afd87fce00c2dbfb0cff2a"
PACKAGE = "src/vehicle_dynamics_toolkit"
PROTOCOL = (
    "lab/__init__.py",
    "lab/p0.py",
    "lab/p0_download.py",
    "lab/a2d2_source.py",
    "lab/road_test.py",
    "lab/blind5.py",
    "lab/blind5_fetch.py",
    "lab/can_event.capnp",
    "lab/data/p0-lock.json",
    "lab/data/blind5-lock.json",
    "lab/data/blind5.json",
)
CASES = ("tests/test_p0.py", "tests/test_blind5.py")
LOCK = "lab/data/current-audi-source.json"
LOCK_SHA256 = "620d6585042be53f24bd30998991d803df0686ea84a89eb9f59de0d4df915b4f"


def digest(path):
    return hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest()


def check_current(root=ROOT):
    """Pin the source tree, including both published locks, independently of imports."""
    if digest(root / LOCK) != LOCK_SHA256:
        raise ValueError("Current source manifest changed")
    expected = json.loads((root / LOCK).read_bytes())["sha256"]
    files = {
        p.relative_to(root).as_posix()
        for p in (root / PACKAGE).rglob("*")
        if p.suffix in {".py", ".cpp", ".hpp"} and p.is_file()
    }
    if files | set(PROTOCOL) != set(expected):
        raise ValueError("Current source file set changed")
    for name, sha in expected.items():
        if digest(root / name) != sha:
            raise ValueError(f"Current source mismatch: {name}")
    return expected


def check_imports(expected):
    """An installed wheel is allowed only if its actual imported source matches."""
    from lab import blind5, p0, road_test
    from vehicle_dynamics_toolkit import lateral_dynamics, simulation, vehicle

    for name, module in tuple(sys.modules.items()):
        if name.split(".")[0] not in {"lab", "vehicle_dynamics_toolkit"}:
            continue
        key = name.replace(".", "/")
        if key.startswith("vehicle_dynamics_toolkit"):
            key = "src/" + key
        key += "/__init__.py" if hasattr(module, "__path__") else ".py"
        if key in expected and digest(Path(module.__file__)) != expected[key]:
            raise ValueError(f"Imported source mismatch: {key}")
    if (
        road_test.DynamicsModel is not simulation.DynamicsModel
        or road_test.Vehicle is not vehicle.Vehicle
    ):
        raise ValueError("Mixed current plant imports")
    if simulation.integrate_lateral is not lateral_dynamics.integrate_lateral:
        raise ValueError("Mixed lateral dynamics imports")
    if p0.check_lock is not blind5.check_lock:
        raise ValueError("Mixed protocol imports")


def extract(target, revision, paths):
    # Read the two exact Git objects, never a working-tree substitute.
    try:
        data = subprocess.check_output(
            [
                "git",
                "--no-replace-objects",
                "-c",
                "core.autocrlf=false",
                "archive",
                "--format=tar",
                revision,
                "--",
                *paths,
            ],
            cwd=ROOT,
        )
    except (FileNotFoundError, subprocess.CalledProcessError) as exc:
        raise RuntimeError(
            f"Full local Git clone required with object {revision}"
        ) from exc
    with tarfile.open(fileobj=io.BytesIO(data)) as archive:
        for member in archive:
            if member.isdir():
                continue
            path = (target / member.name).resolve()
            if not member.isfile() or not path.is_relative_to(target):
                raise ValueError(member.name)
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("xb") as stream:
                stream.write(archive.extractfile(member).read())


def run(target: Path) -> None:
    target = target.resolve()
    if target.is_relative_to(ROOT):
        raise ValueError("Choose a new directory outside the checkout")
    target.mkdir(parents=True, exist_ok=False)
    extract(target, REVISION, [PACKAGE])
    extract(target, SNAPSHOT, [*PROTOCOL, *CASES])
    env = os.environ.copy()
    for name in list(env):
        if name.startswith("PYTEST_"):
            env.pop(name)
    env.update(
        TMP=str(target),
        TEMP=str(target),
        TMPDIR=str(target),
        PYTEST_DISABLE_PLUGIN_AUTOLOAD="1",
    )
    code = """
import sys
from pathlib import Path
root = Path.cwd()
sys.path[:0] = [str(root / 'src'), str(root)]
import pytest
from lab import p0, blind5
from vehicle_dynamics_toolkit import simulation, vehicle, lateral_dynamics
def verify_origins():
    for name, mod in tuple(sys.modules.items()):
        top = name.split('.')[0]
        if top in ('lab', 'vehicle_dynamics_toolkit'):
            base = root / ('src' if top != 'lab' else '') / top
            if not Path(mod.__file__).resolve().is_relative_to(base):
                raise RuntimeError('Mixed historical import: ' + name)
verify_origins()
p0.check_lock()
blind5.check_lock()
passed = []
class Audit:
    def pytest_runtest_logreport(self, report):
        if report.when == 'call' and report.passed:
            passed.append(report.nodeid)
status = pytest.main(['-q', '-p', 'no:cacheprovider', '--rootdir=.', 'tests'], plugins=[Audit()])
if len(passed) != 7:
    raise RuntimeError(f'Expected all seven original tests to pass, got {passed}')
verify_origins()
raise SystemExit(status)
"""
    print(
        f"Historical plant {REVISION}, protocol and tests {SNAPSHOT} in {target}",
        flush=True,
    )
    subprocess.run(
        [sys.executable, "-I", "-B", "-c", code], cwd=target, env=env, check=True
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("target", type=Path, help="New isolated output directory")
    run(parser.parse_args().target)
