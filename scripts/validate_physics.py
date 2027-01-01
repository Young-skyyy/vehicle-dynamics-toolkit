"""Compatibility entry point for vdt physics."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from vehicle_dynamics_toolkit.cli import main

if __name__ == "__main__":
    raise SystemExit(main(["physics", *sys.argv[1:]]))
