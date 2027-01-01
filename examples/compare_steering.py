"""Supply your own steering controller alongside the installed baselines."""

import sys
from stanley import Stanley

from vehicle_dynamics_toolkit.cli import main
from vehicle_dynamics_toolkit.control import LaneChange, PurePursuit
from vehicle_dynamics_toolkit.presentation.table import print_comparison
from vehicle_dynamics_toolkit.presentation.steering import plot as plot


def controllers(gain):
    # Add a new callable here. Each run gets a fresh instance.
    return {
        "Stanley": Stanley(gain=gain),
        "Pure Pursuit 4 m": PurePursuit(4),
        "Pure Pursuit 8 m": PurePursuit(8),
    }


def compare(speed, length, gain):
    path, results = LaneChange(speed, length, gain).run(controllers)
    print_comparison(results, length)
    return path, results


if __name__ == "__main__":
    raise SystemExit(
        main(["steer", *sys.argv[1:]], factory=controllers, interactive=True)
    )
