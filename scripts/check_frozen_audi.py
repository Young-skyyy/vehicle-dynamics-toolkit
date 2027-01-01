"""Run the historical Audi protocol tests in a separate, version-pinned tree."""

import argparse
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REVISION = "cf12bbbc69e0c5b50a623492683471523f6c927e"


def run(target: Path) -> None:
    target = target.resolve()
    if target.is_relative_to(ROOT):
        raise ValueError("Choose a new directory outside the checkout")
    target.mkdir(parents=True, exist_ok=False)
    # Obtain the complete historical package (including transitive imports)
    # without modifying the worktree or using the current plant as a fallback.
    package = "src/vehicle_dynamics_toolkit"
    files = (
        subprocess.check_output(
            ["git", "ls-tree", "-r", "--name-only", REVISION, "--", package], cwd=ROOT
        )
        .decode()
        .splitlines()
    )
    for name in files:
        path = target / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(
            subprocess.check_output(["git", "show", f"{REVISION}:{name}"], cwd=ROOT)
        )
    # The protocol itself includes uncommitted files. Copy them verbatim,
    # then let the original lock checks reject any incompatible source.
    for name in (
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
        "tests/test_p0.py",
        "tests/test_blind5.py",
    ):
        path = target / name
        path.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ROOT / name, path)
    (target / "lab/__init__.py").touch()
    env = os.environ.copy()
    deps = [
        p
        for p in env.get("PYTHONPATH", "").split(os.pathsep)
        if p and not Path(p).resolve().is_relative_to(ROOT)
    ]
    env["PYTHONPATH"] = os.pathsep.join([str(target / "src"), str(target), *deps])
    env["TMP"] = env["TEMP"] = str(target)
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    env.pop("PYTEST_ADDOPTS", None)
    env.pop("PYTEST_CURRENT_TEST", None)
    code = """
from pathlib import Path
import pytest
from lab import p0, blind5
from vehicle_dynamics_toolkit import simulation, vehicle, lateral_dynamics
for module in (p0, blind5, simulation, vehicle, lateral_dynamics):
    if not Path(module.__file__).resolve().is_relative_to(Path.cwd()):
        raise RuntimeError(module.__file__)
p0.check_lock()
blind5.check_lock()
raise SystemExit(pytest.main(["-q", "-p", "no:cacheprovider", "tests"]))
"""
    print(f"Frozen plant {REVISION} in {target}", flush=True)
    subprocess.run([sys.executable, "-c", code], cwd=target, env=env, check=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("target", type=Path, help="New isolated output directory")
    run(parser.parse_args().target)
