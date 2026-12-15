"""Run python -m lab.build from the checkout after pip install -e ."""

import base64
import csv
import json
import math
from pathlib import Path

from .follow import aggregate, replay, scores
from .pursuit import ReferencePath, metrics, run, s_curve

OUT = Path("build/lab")


def export(name, rows):
    with (OUT / (name + ".csv")).open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerows(rows)


def experiment():
    OUT.mkdir(parents=True, exist_ok=True)
    episodes = list(replay())
    stats = aggregate(episodes)
    roads = [
        {"id": k, "collision": c, "scores": scores(a), "trace": a.round(5).tolist()}
        for k, a, c in episodes
    ]
    roads.sort(key=lambda r: r["scores"]["gap"][0], reverse=True)
    export(
        "following",
        [
            [
                "episode",
                "s",
                "leader_mps",
                "measured_mps",
                "idm_mps",
                "gap_m",
                "idm_gap_m",
                "baseline_gap_m",
            ]
        ]
        + [[k, *row] for k, a, _ in episodes for row in a],
    )
    tracks = {}
    table = []
    samples = [
        [
            "speed_mps",
            "length_m",
            "lookahead_m",
            "t_s",
            "rear_x_m",
            "rear_y_m",
            "error_cm",
            "steer_deg",
            "heading_rad",
            "target_x_m",
            "target_y_m",
        ]
    ]
    for length in (24, 30, 42):
        path = ReferencePath(s_curve(length=length))
        for speed in (6, 8, 12):
            for look in (4, 6, 8):
                points = run(path, look, speed, (12 + length) / speed + 5)
                values = metrics(points, length)
                row = dict(speed_mps=speed, length_m=length, lookahead_m=look, **values)
                table.append(row)
                series = [
                    [
                        p.sample.time_s,
                        p.sample.rear_x_m,
                        p.rear_y_m,
                        p.sample.lateral_error_m * 100,
                        math.degrees(p.sample.front_steer_rad),
                        p.heading,
                        p.target_x,
                        p.target_y,
                    ]
                    for p in points
                ]
                samples.extend([[speed, length, look, *v] for v in series])
                tracks[f"{speed}-{length}-{look}"] = dict(
                    **row, trace=[[round(x, 5) for x in v] for v in series]
                )
    export("samples", samples)
    export("summary", [list(table[0])] + [list(row.values()) for row in table])
    return {"stats": stats, "roads": roads, "tracks": tracks}


def render(data):
    payload = json.dumps(data, allow_nan=False, separators=(",", ":"))
    (OUT / "report.json").write_text(payload, encoding="utf8")
    template = Path(__file__).with_name("template.html").read_text(encoding="utf8")
    template = template.replace(
        "__CAR__",
        base64.b64encode(Path(__file__).with_name("coupe.png").read_bytes()).decode(
            "ascii"
        ),
    )
    for asset in ("studio.css", "studio.js"):
        template = template.replace(
            "__" + asset + "__",
            Path(__file__).with_name(asset).read_text(encoding="utf8"),
        )
    (OUT / "index.html").write_text(
        template.replace("__DATA__", payload), encoding="utf8"
    )


if __name__ == "__main__":
    render(experiment())
