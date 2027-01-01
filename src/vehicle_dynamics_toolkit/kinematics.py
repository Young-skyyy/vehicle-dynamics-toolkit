"""Longitudinal integration shared by vehicle and car-following models."""

from __future__ import annotations

import math

KMH_TO_MS = 1.0 / 3.6
MS_TO_KMH = 3.6


def _validate_time_grid(dt: float, duration: float) -> None:
    if not math.isfinite(dt) or dt <= 0:
        raise ValueError("dt must be finite and positive")
    if not math.isfinite(duration) or duration < 0:
        raise ValueError("duration must be finite and non-negative")


def _advance_speed(speed: float, acceleration: float, dt: float) -> tuple[float, float]:
    """Ballistic update, resolving a stop inside the interval (no reverse motion)."""
    moving_time = min(dt, -speed / acceleration) if acceleration < 0 else dt
    distance = speed * moving_time + 0.5 * acceleration * moving_time**2
    return max(0.0, speed + acceleration * dt), max(0.0, distance)
