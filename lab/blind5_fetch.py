"""Pinned public commaCarSegments release. Only fetch preselected Audi segments."""

import argparse
import hashlib
import json
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from urllib.request import urlopen

BASE = "https://huggingface.co/datasets/commaai/commaCarSegments/resolve/edb6480d0e0b5775fde7150c01bcdd5b78d0ad32/"
PILOT = "ba887e08d70adcd1"
MANIFEST = "aa7b9a1691223074cc98da41b4f3b49c3730bfff7477cbd218c511e90f9252e2"


def selected(database):
    seen = {PILOT}
    result = {}
    for model in ("AUDI_Q3_MK2", "AUDI_A3_MK3"):
        for path in database[model]:
            device = path.split("/")[0]
            if device in seen:
                continue
            seen.add(device)
            name = (
                ("Q3" if "Q3" in model else "A3") + "-" + str(len(result) + 1).zfill(2)
            )
            result[name] = path.removesuffix("/s") + "/rlog.zst"
    return result


def download(url):
    for attempt in range(4):
        try:
            with urlopen(url, timeout=60) as response:
                return response.read()
        except OSError:
            if attempt == 3:
                raise
            time.sleep(1 + attempt)


def fetch(dest):
    dest.mkdir(parents=True, exist_ok=True)
    db = download(BASE + "database.json")
    if hashlib.sha256(db).hexdigest() != MANIFEST:
        raise ValueError("Changed release manifest")
    records = selected(json.loads(db))

    def one(item):
        name, path = item
        file = dest / (name + ".zst")
        if not file.exists():
            data = download(BASE + "segments/" + path)
            if not data.startswith(bytes.fromhex("28b52ffd")):
                raise ValueError("Not a zstd frame")
            file.write_bytes(data)
        return name, hashlib.sha256(file.read_bytes()).hexdigest()

    with ThreadPoolExecutor(4) as pool:
        hashes = dict(pool.map(one, records.items()))
    if len(set(hashes.values())) != len(hashes):
        raise ValueError("Duplicate log")
    return hashes


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--cache", type=Path, required=True)
    hashes = fetch(p.parse_args().cache)
    print(json.dumps(hashes, indent=2))
