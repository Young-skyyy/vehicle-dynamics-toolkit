"""Shared experiment definition for installed commands and custom controllers."""

from collections.abc import Callable, Mapping
from dataclasses import dataclass
import math

import numpy as np

from ..planar import PlanarConfig
from .closed_loop import BEND_START_M, PathSample, PurePursuit, State, s_curve, simulate
from .stanley import Stanley
from .tracking import PursuitCommand, ReferencePath, SteeringLimits

Controller = Callable[[State, ReferencePath], float | PursuitCommand]
Factory = Callable[[float], Mapping[str, Controller]]
Traces = dict[str, list[PathSample]]


def controllers(gain: float) -> Mapping[str, Controller]:
    return {
        "Stanley": Stanley(gain=gain),
        "Pure Pursuit 4 m": PurePursuit(4),
        "Pure Pursuit 8 m": PurePursuit(8),
    }


@dataclass(frozen=True)
class LaneChange:
    speed: float = 12
    length: float = 24
    gain: float = 2

    def __post_init__(self) -> None:
        if not all(
            math.isfinite(v) and v > 0 for v in (self.speed, self.length, self.gain)
        ):
            raise ValueError("Speed, length and gain must be positive and finite")
        if BEND_START_M + self.length > 150:
            raise ValueError("The bend must fit inside the 150 m reference path")

    def run(
        self, factory: Factory = controllers, *, planar: PlanarConfig | None = None
    ) -> tuple[ReferencePath, dict[str, Traces]]:
        """Keep eight seconds after the bend and a straight beyond the last target."""
        duration = (BEND_START_M + self.length) / self.speed + 8
        points = s_curve(length=self.length)
        end = max(175.0, duration * self.speed + 10.0)
        path = ReferencePath(np.vstack([points, [end, points[-1, 1]]]))
        results: dict[str, Traces] = {}
        for mode, limits in (("ideal", None), ("limited", SteeringLimits())):
            # Stateful controllers must never inherit memory from the previous mode.
            runs = factory(self.gain)
            if not runs or (results and runs.keys() != results["ideal"].keys()):
                raise ValueError(
                    "Provide the same nonempty controller set in both modes"
                )
            results[mode] = {
                name: simulate(
                    path, controller, speed=self.speed, duration=duration,
                    limits=limits, planar=planar,
                )
                for name, controller in runs.items()
            }
        return path, results
