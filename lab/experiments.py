"""Pair controllers on identical paths and fit IDM only on other recordings."""

import math
from dataclasses import asdict

import numpy as np

from .follow import aggregate, cross_validate, replay, scores
from .pursuit import DEFAULT_LIMITS, ReferencePath, compare_steering, metrics, s_curve

LANE_COLUMNS = (
    "t_s",
    "rear_x_m",
    "rear_y_m",
    "error_cm",
    "steer_deg",
    "heading_rad",
    "target_x_m",
    "target_y_m",
    "command_deg",
)
ROAD_COLUMNS = (
    "s",
    "leader_mps",
    "measured_mps",
    "idm_mps",
    "gap_m",
    "idm_gap_m",
    "baseline_gap_m",
)


def _lane_trace(points):
    for p in points:
        yield [
            p.sample.time_s,
            p.sample.rear_x_m,
            p.rear_y_m,
            p.sample.lateral_error_m * 100,
            math.degrees(p.sample.front_steer_rad),
            p.heading,
            p.target_x,
            p.target_y,
            math.degrees(p.command_rad),
        ]


def lane_changes():
    results = {"tracks": {}, "constrained": {}, "limits": asdict(DEFAULT_LIMITS)}
    for length in (24, 30, 42):
        path = ReferencePath(s_curve(length=length))
        for speed in (6, 8, 12):
            for look in (4, 6, 8):
                runs = compare_steering(path, look, speed, length)
                for profile, points in zip(
                    ("tracks", "constrained"), runs, strict=True
                ):
                    results[profile][f"{speed}-{length}-{look}"] = {
                        "speed_mps": speed,
                        "length_m": length,
                        "lookahead_m": look,
                        **metrics(points, length),
                        "trace": list(_lane_trace(points)),
                    }
    return results


def following():
    episodes = list(replay())
    cv = cross_validate(episodes)
    predictions = cv.pop("predictions")
    sessions = cv.pop("episode_session")
    roads = []
    for key, trace, collision in episodes:
        candidate = trace.copy()
        candidate[:, [3, 5]] = predictions[key]
        roads.append(
            {
                "id": key,
                "collision": collision,
                "scores": scores(trace),
                "trace": trace.tolist(),
                "session": sessions[key],
                "fitted_scores": scores(candidate),
                "fitted": predictions[key],
            }
        )
    roads.sort(key=lambda road: road["scores"]["gap"][0], reverse=True)
    return {"stats": aggregate(episodes), "roads": roads, "validation": cv}


def viewer_data(data):
    """Quantize display traces only. The CSV exporter retains full precision."""
    view = dict(data)
    for mode in ("tracks", "constrained"):
        view[mode] = {
            key: {**run, "trace": np.round(run["trace"], 5).tolist()}
            for key, run in data[mode].items()
        }
    view["roads"] = [
        {
            **road,
            "trace": np.round(road["trace"], 5).tolist(),
            "fitted": np.round(road["fitted"], 5).tolist(),
        }
        for road in data["roads"]
    ]
    return view
