"""Check timestamp coverage only on the remaining untouched dates in A2D2 semantic bus."""

import argparse
import json
from pathlib import Path

import numpy as np

from . import p0_download
from .a2d2_source import UNITS
from .p0 import FROZEN, sparse, valid_origins

EXTRA = {
    "20181008095521": (405609984, 205716374),
    "20181016082154": (611328000, 77382168),
    "20181016125231": (688712192, 195522427),
    "20181204135952": (1424760320, 120918421),
    "20181204154421": (1545680384, 41561504),
    "20181204170238": (1587243520, 57698087),
}


def coverage(path):
    frames = json.loads(path.read_bytes())
    streams = {}
    for name in UNITS:
        times = np.unique(
            [
                t
                for f in frames
                for t in f["flexray"].get(name, {}).get("timestamps", [])
            ]
        )
        if not len(times):
            return 0
        # Only the clocks enter this necessary condition for a complete input set.
        streams[name] = np.column_stack((times, np.zeros(len(times))))
    d = sparse(streams)
    return len(valid_origins(d, FROZEN.controls(d), 250))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--cache", type=Path, required=True)
    root = ap.parse_args().cache
    original = p0_download.MEMBERS
    try:
        p0_download.MEMBERS = EXTRA
        p0_download.fetch(root)
    finally:
        p0_download.MEMBERS = original
    for k in EXTRA:
        print(k, coverage(root / (k + ".json")), flush=True)
