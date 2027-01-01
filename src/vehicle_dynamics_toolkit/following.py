"""Intelligent Driver Model and speed-profile replay."""

from __future__ import annotations

import itertools
import math

from .kinematics import KMH_TO_MS, MS_TO_KMH, _advance_speed, _validate_time_grid

DEFAULT_HEADWAY_S = 1.5


def idm_acceleration(
    v_ego: float,
    v_leader: float,
    gap: float,
    v0: float | None = None,
    T: float = DEFAULT_HEADWAY_S,
    s0: float = 2.0,
    a: float = 1.4,
    b: float = 2.0,
    delta: int = 4,
) -> float:
    """Return acceleration (m/s²) for speeds in m/s and bumper gap in m.

    T is the desired time headway in seconds. s0 is standstill clearance
    in meters. a and b are positive acceleration and braking magnitudes.
    The free-road setpoint v0 defaults to 30 m/s, independent of the leader.
    """
    if v0 is None:
        v0 = 30.0  # desired free-road speed, independent of the leading car

    if not all(math.isfinite(x) for x in (v_ego, v_leader, gap, v0, T, s0, a, b)):
        raise ValueError("IDM inputs must be finite")
    if min(v_ego, v_leader, v0, T, s0) < 0 or a <= 0 or b <= 0 or delta <= 0:
        raise ValueError("invalid IDM speed or model parameters")

    if v_ego <= 0 and v0 <= 0:
        return 0.0

    if v0 == 0:
        return -b  # explicit stop request, not a near-zero denominator
    dv = v_ego - v_leader  # positive when closing

    s_star = s0 + max(0, v_ego * T + v_ego * dv / (2 * math.sqrt(a * b)))

    free_road = 1.0 - (v_ego / v0) ** delta

    interaction = (s_star / max(gap, 0.1)) ** 2

    return a * (free_road - interaction)


def _following_history(
    lead_profile: list[tuple[float, float]],
    follower_kmh: float,
    gap_m: float,
    dt: float,
    desired_kmh: float,
    max_deceleration: float,
    headway_s: float,
) -> dict:
    """IDM controller + bounded longitudinal actuator; all samples are at t_i.

    Commands apply over [t_i, t_i+1]. Negative gaps are retained as collision
    evidence; the model never teleports a car to maintain a positive gap.
    """
    if len(lead_profile) < 2 or lead_profile[0][0] != 0:
        raise ValueError("lead_profile needs at least two points starting at t=0")
    if any(
        not math.isfinite(t) or not math.isfinite(v) or v < 0 for t, v in lead_profile
    ):
        raise ValueError("profile times and speeds must be finite; speeds >= 0")
    if any(b[0] <= a[0] for a, b in itertools.pairwise(lead_profile)):
        raise ValueError("profile times must be strictly increasing")
    duration = lead_profile[-1][0]
    _validate_time_grid(dt, duration)
    if (
        not all(
            math.isfinite(x)
            for x in (follower_kmh, gap_m, desired_kmh, max_deceleration)
        )
        or min(follower_kmh, desired_kmh, gap_m) < 0
        or max_deceleration <= 0
    ):
        raise ValueError("invalid following scenario parameters")
    steps = max(1, math.ceil(duration / dt - 1e-12))
    times = [i * dt for i in range(steps)] + [duration]
    lead_speeds = []
    segment = 0
    for t in times:
        while segment < len(lead_profile) - 2 and t > lead_profile[segment + 1][0]:
            segment += 1
        t0, v0 = lead_profile[segment]
        t1, v1 = lead_profile[segment + 1]
        lead_speeds.append((v0 + (v1 - v0) * (t - t0) / (t1 - t0)) * KMH_TO_MS)
    result: dict = {
        key: [] for key in ("time", "gap_m", "follower_kmh", "leader_kmh", "acc_ms2")
    }
    result["collision_s"] = None
    speed = follower_kmh * KMH_TO_MS
    gap = gap_m
    for i, t in enumerate(times):
        command = idm_acceleration(
            speed, lead_speeds[i], gap, v0=desired_kmh * KMH_TO_MS, T=headway_s
        )
        command = max(-max_deceleration, min(1.4, command))
        if speed == 0:
            command = max(0.0, command)
        result["time"].append(t)
        result["gap_m"].append(gap)
        result["follower_kmh"].append(speed * MS_TO_KMH)
        result["leader_kmh"].append(lead_speeds[i] * MS_TO_KMH)
        result["acc_ms2"].append(command)
        if gap <= 0 and result["collision_s"] is None:
            result["collision_s"] = t
        if i + 1 < len(times):
            h = times[i + 1] - t
            speed, distance = _advance_speed(speed, command, h)
            gap += 0.5 * (lead_speeds[i] + lead_speeds[i + 1]) * h - distance
    return result


def car_following_simulation(
    lead_speed_kmh: float = 60,
    follower_speed_kmh: float = 70,
    initial_gap_m: float = 30,
    duration_s: float = 30,
    dt: float = 0.1,
    desired_speed_kmh: float = 80,
    max_deceleration: float = 8.0,
    *,
    headway_s: float = DEFAULT_HEADWAY_S,
) -> dict:
    """Constant-speed lead car; desired cruise speed is independent of it.

    max_deceleration limits the actuator in m/s². headway_s sets IDM's T.
    Negative gaps remain visible even when braking saturates.
    """
    _validate_time_grid(dt, duration_s)
    # A tiny positive profile horizon also allows an initial-state-only request.
    result = _following_history(
        [(0, lead_speed_kmh), (duration_s if duration_s > 0 else dt, lead_speed_kmh)],
        follower_speed_kmh,
        initial_gap_m,
        dt,
        desired_speed_kmh,
        max_deceleration,
        headway_s,
    )
    if duration_s == 0:
        for key in ("time", "gap_m", "follower_kmh", "leader_kmh", "acc_ms2"):
            result[key] = result[key][:1]
        result["collision_s"] = 0.0 if initial_gap_m == 0 else None
    result["leader_kmh"] = lead_speed_kmh
    # Legacy display labels are part of the original return contract.
    result["status"] = [
        "安全" if gap > 15 else "警告" if gap > 5 else "危险！"
        for gap in result["gap_m"]
    ]
    return result


def acc_simulation(
    lead_profile: list[tuple[float, float]] | None = None,
    follower_v0_kmh: float = 50,
    initial_gap_m: float = 40,
    dt: float = 0.1,
    desired_speed_kmh: float = 80,
    max_deceleration: float = 8.0,
    *,
    headway_s: float = DEFAULT_HEADWAY_S,
) -> dict:
    """ACC with a separate cruise setpoint and bounded acceleration.

    lead_profile contains (time_s, speed_kmh). The first sample is the true
    initial state. A stopped leader leaves the cruise setpoint unchanged.
    headway_s is the desired IDM time gap, distinct from observation step dt.
    """
    if lead_profile is None:
        lead_profile = [(0, 0), (5, 40), (10, 80), (20, 80), (30, 40), (35, 0)]
    return _following_history(
        lead_profile,
        follower_v0_kmh,
        initial_gap_m,
        dt,
        desired_speed_kmh,
        max_deceleration,
        headway_s,
    )
