"""Regenerate the US-101 fixture from USDOT NGSIM, without model-based selection."""

import csv
import io
import sys
from pathlib import Path
from urllib.request import urlopen

URL = "https://data.transportation.gov/resource/8ect-6jqj.csv?$select=vehicle_id,frame_id,global_time,local_y,v_length,v_class,v_vel,lane_id,preceding&$where=location=%27us-101%27%20AND%20frame_id%3C=250&$limit=50000"
DATA = Path(__file__).parent / "data" / "us101.csv"


def extract(raw):
    rows = {}
    for r in csv.DictReader(io.StringIO(raw)):
        key = int(r["global_time"]), int(r["vehicle_id"])
        if key in rows and rows[key] != r:
            raise ValueError(f"Conflicting observations {key}")
        rows[key] = r
    if len(rows) >= 50000:
        raise ValueError("Check query pagination")
    used = set()
    for t, ego in sorted(rows):
        session = t - int(rows[t, ego]["frame_id"]) * 100
        if (session, ego) in used:
            continue
        lead = int(rows[t, ego]["preceding"])
        if not lead:
            continue
        lane = rows[t, ego]["lane_id"]
        block = []
        for i in range(101):
            time = t + i * 100
            a, b = rows.get((time, ego)), rows.get((time, lead))
            if not a or not b or int(a["preceding"]) != lead:
                break
            if any(r["v_class"] != "2" or r["lane_id"] != lane for r in (a, b)):
                break
            gap = (
                float(b["local_y"]) - float(b["v_length"]) - float(a["local_y"])
            ) * 0.3048
            if gap <= 0:
                break
            block.append(
                (
                    t,
                    ego,
                    lead,
                    i / 10,
                    round(float(b["v_vel"]) * 0.3048, 7),
                    round(float(a["v_vel"]) * 0.3048, 7),
                    round(gap, 7),
                )
            )
        if len(block) == 101:
            used.add((session, ego))
            yield from block


if __name__ == "__main__":
    raw = (
        Path(sys.argv[1]).read_text()
        if len(sys.argv) > 1
        else urlopen(URL, timeout=60).read().decode()
    )
    records = list(extract(raw))
    if not records:
        raise ValueError("No complete episodes")
    with DATA.open("w", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(
            ["start_ms", "ego", "lead", "t", "leader_mps", "ego_mps", "gap_m"]
        )
        writer.writerows(records)
