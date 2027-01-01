"""Front-axle Stanley steering controller."""

import math
from dataclasses import dataclass

import numpy as np

from .closed_loop import State
from .tracking import ReferencePath


@dataclass(frozen=True)
class Stanley:
    gain: float = 2.0  # 1/s
    softening: float = 1.0  # m/s

    def __call__(self, state: State, path: ReferencePath) -> float:
        # Project the front axle onto the nearest reference segment.
        yaw = state.heading_rad
        front = np.array(
            [
                state.rear_x_m + state.wheelbase_m * math.cos(yaw),
                state.rear_y_m + state.wheelbase_m * math.sin(yaw),
            ]
        )
        index, _, left_error = path.project(front)
        dx, dy = path.segments[index]
        heading_error = math.remainder(math.atan2(dy, dx) - yaw, 2 * math.pi)
        # A car left of the path must steer right.
        return heading_error - math.atan2(
            self.gain * left_error, state.speed_mps + self.softening
        )
