"""Check the intake decoder independently against the public DBC on pilot only."""

import argparse
import hashlib
from pathlib import Path

import cantools
import numpy as np

from lab.blind5 import PILOT_HASH, STEERING_RATIO, decode, digest, read_bus


def check(pilot, dbc):
    if (
        digest(pilot) != PILOT_HASH
        or hashlib.sha256(dbc.read_bytes()).hexdigest()
        != "863f8e4b1bd26b4006f43f186e42f398bc7537fbfadf0b55d0edbe5ab50c2f67"
    ):
        raise ValueError("Use only the documented development log and DBC")
    db = cantools.database.load_file(dbc, strict=False)
    bus = read_bus(pilot)
    d, ok, forward = decode(bus)
    first = max(bus[k][0][0] for k in (253, 257, 262, 134, 289, 173))

    def signal(msg, name):
        data = bus[msg]
        vals = [
            db.decode_message(msg, v.to_bytes(8, "little"), decode_choices=False)[name]
            for _, v in data
        ]
        idx = (
            np.searchsorted(
                [t for t, _ in data], first + d.time_us * 1000, side="right"
            )
            - 1
        )
        return np.asarray(vals)[idx]

    np.testing.assert_allclose(d.observed[:, 0], signal(253, "ESP_v_Signal") / 3.6)
    np.testing.assert_allclose(
        d.observed[:, 1],
        np.deg2rad(
            signal(257, "ESP_Gierrate") * (1 - 2 * signal(257, "ESP_VZ_Gierrate"))
        ),
    )
    np.testing.assert_allclose(d.observed[:, 2], signal(257, "ESP_Laengsbeschl"))
    np.testing.assert_allclose(
        d.observed[:, 3], signal(257, "ESP_Querbeschleunigung") * 9.80665
    )
    np.testing.assert_allclose(d.pedal, signal(289, "MO_Fahrpedalrohwert_01") / 100)
    np.testing.assert_allclose(d.pressure_bar, signal(262, "ESP_Bremsdruck"))
    np.testing.assert_allclose(
        d.steer_rad,
        np.deg2rad(
            signal(134, "LWI_Lenkradwinkel")
            * (1 - 2 * signal(134, "LWI_VZ_Lenkradwinkel"))
        )
        / STEERING_RATIO,
    )
    np.testing.assert_array_equal(
        forward, np.isin(signal(173, "GE_Fahrstufe"), [8, 9, 10, 13, 14])
    )
    print("Matched independent DBC decoding at", len(ok), "grid times")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("pilot", type=Path)
    p.add_argument("dbc", type=Path)
    args = p.parse_args()
    check(args.pilot, args.dbc)
