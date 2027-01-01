"""Fetch only three semantic-bus JSON members, pinned to Audi's S3 object."""

import argparse
import hashlib
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from urllib.request import Request, urlopen

URL = "https://aev-autonomous-driving-dataset.s3.eu-central-1.amazonaws.com/camera_lidar_semantic_bus.tar"
ETAG = '"db305f238d84ca65c0ac42bf1fb266e4-197"'
MEMBERS = {
    "20180925101535": (81119744, 50541879),
    "20181107132300": (884236288, 24471149),
    "20181108084007": (1015455232, 60964561),
}
CHUNK = 2**21


def piece(span):
    start, end = span
    for i in range(5):
        try:
            req = Request(
                URL, headers={"Range": f"bytes={start}-{end - 1}", "If-Match": ETAG}
            )
            with urlopen(req, timeout=45) as r:
                if (
                    r.status != 206
                    or r.headers.get("Content-Range")
                    != f"bytes {start}-{end - 1}/1644953600"
                    or r.headers.get("ETag") != ETAG
                ):
                    raise ValueError("Wrong archive or range")
                data = r.read()
                if len(data) != end - start:
                    raise OSError("Partial response")
                return data
        except OSError:
            if i == 4:
                raise
            time.sleep(1 + i)


def fetch(root):
    root.mkdir(parents=True, exist_ok=True)
    with ThreadPoolExecutor(6) as pool:
        for key, (start, length) in MEMBERS.items():
            target = root / (key + ".json")
            if not target.exists():
                tmp = target.with_suffix(".part")
                with tmp.open("wb") as out:
                    for data in pool.map(
                        piece,
                        [
                            (p, min(p + CHUNK, start + length))
                            for p in range(start, start + length, CHUNK)
                        ],
                    ):
                        out.write(data)
                tmp.replace(target)
            print(key, hashlib.sha256(target.read_bytes()).hexdigest(), flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--cache", type=Path, required=True)
    fetch(ap.parse_args().cache)
