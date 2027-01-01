"""Build the offline viewer, experiment CSVs and independently auditable capture."""

import argparse
import base64
import csv
import json
from pathlib import Path

from .a2d2 import PUBLISHED
from .experiments import (
    LANE_COLUMNS,
    ROAD_COLUMNS,
    following,
    lane_changes,
    viewer_data,
)
from .inspection import inspect_capture

OUT = Path("build/lab")
ROOT = Path(__file__).parent


def write_csv(path, columns, rows):
    with path.open("w", encoding="utf8", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(columns)
        writer.writerows(rows)


def write_tables(directory, data):
    for mode, prefix in (("tracks", ""), ("constrained", "constrained_")):
        runs = data[mode].values()
        fields = [k for k in next(iter(runs)) if k != "trace"]
        write_csv(
            directory / f"{prefix}summary.csv",
            fields,
            ([r[k] for k in fields] for r in runs),
        )
        write_csv(
            directory / f"{prefix}samples.csv",
            ("speed_mps", "length_m", "lookahead_m", *LANE_COLUMNS),
            (
                [r["speed_mps"], r["length_m"], r["lookahead_m"], *row]
                for r in runs
                for row in r["trace"]
            ),
        )
    write_csv(
        directory / "following.csv",
        ("episode", *ROAD_COLUMNS, "fitted_mps", "fitted_gap_m", "session"),
        (
            [r["id"], *row, *fit, r["session"]]
            for r in data["roads"]
            for row, fit in zip(r["trace"], r["fitted"], strict=True)
        ),
    )
    folds = data["validation"]["folds"]
    write_csv(directory / "folds.csv", folds[0].keys(), (r.values() for r in folds))


def experiment(output=OUT):
    directory = Path(output)
    directory.mkdir(parents=True, exist_ok=True)
    data = {
        "schema_version": 2,
        "columns": {"lane": LANE_COLUMNS, "following": ROAD_COLUMNS},
        "road_test": json.loads(PUBLISHED.read_text(encoding="utf8")),
        "inspection": inspect_capture(directory / "capture"),
        **following(),
        **lane_changes(),
    }
    write_tables(directory, data)
    return viewer_data(data)


def render(data, output=OUT):
    directory = Path(output)
    directory.mkdir(parents=True, exist_ok=True)
    payload = json.dumps(data, allow_nan=False, separators=(",", ":"))
    (directory / "report.json").write_text(payload, encoding="utf8")
    template = (ROOT / "template.html").read_text(encoding="utf8")
    template = template.replace(
        "__CAR__", base64.b64encode((ROOT / "coupe.png").read_bytes()).decode("ascii")
    )
    # Inline separate source files in one module so file:// works without a server.
    scripts = (
        "view/canvas.js",
        "view/experiments.js",
        "view/inspection.js",
        "view/road_test.js",
        "studio.js",
    )
    bundle = "\n".join((ROOT / name).read_text(encoding="utf8") for name in scripts)
    template = template.replace("__studio.js__", bundle).replace(
        "__studio.css__", (ROOT / "studio.css").read_text(encoding="utf8")
    )
    (directory / "index.html").write_text(
        template.replace("__DATA__", payload.replace("<", r"\u003c")), encoding="utf8"
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=OUT)
    args = parser.parse_args()
    render(experiment(args.output), args.output)
    print((args.output / "index.html").resolve())


if __name__ == "__main__":
    main()
