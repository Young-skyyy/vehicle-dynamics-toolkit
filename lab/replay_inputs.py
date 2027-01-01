"""Audited inputs for paired road replays. Preserve the original R18 sample grids."""

from dataclasses import asdict, dataclass

import numpy as np

from lab import p0, road_test
from lab.a2d2_source import UNITS


@dataclass(frozen=True)
class Channel:
    roots: tuple[str, ...]
    unit: str
    point: str
    evidence: str
    independent: bool = False


@dataclass
class Replay:
    samples: dict[str, np.ndarray]
    channels: dict[str, Channel]
    audit: dict

    def paired_observations(self, targets, inputs):
        """Declare model dependencies before reading the frozen score channels."""
        sources = {root for name in inputs for root in self.channels[name].roots}
        shared = {}
        for target in targets:
            if target not in self.samples or target not in self.channels:
                raise ValueError(f"{target}: unavailable for scoring")
            shared[target] = sorted(sources.intersection(self.channels[target].roots))
        self.audit["paired_targets"] = {"inputs": inputs, "shared_roots": shared}
        return tuple(self.samples[name] for name in targets)

    def independent_truth(self, target, inputs):
        channel = self.channels[target]
        roots = {root for name in inputs for root in self.channels[name].roots}
        if roots.intersection(channel.roots):
            raise ValueError(f"{target}: shared raw source")
        if not channel.independent:
            raise ValueError(f"{target}: no independent verification")
        return self.samples[target]

    def manifest(self):
        return dict(
            self.audit, channels={k: asdict(v) for k, v in self.channels.items()}
        )


def audi(raw):
    """Use the pinned archive reader and existing causal alignment without resampling."""
    if set(raw) != set(UNITS):
        raise ValueError("Expected exactly the pinned A2D2 bus channels")
    d = road_test.align(raw)
    u = p0.FROZEN.controls(d)
    samples = dict(zip(("vx", "yaw", "ax", "ay"), d.observed.T))
    samples.update(t=d.time_us, pressure=d.pressure_bar, controls=u)
    channels = {
        "vx": Channel(("vehicle_speed",), "m/s", "unknown", "bus speed / 3.6"),
        "yaw": Channel(("angular_velocity_omega_z",), "rad/s", "body", "bus deg/s"),
        "ax": Channel(("acceleration_x",), "m/s²", "unknown", "filter/gravity unknown"),
        "ay": Channel(("acceleration_y",), "m/s²", "unknown", "filter/gravity unknown"),
        "throttle": Channel(("accelerator_pedal",), "1", "command", "frozen proxy"),
        "brake": Channel(("brake_pressure",), "1", "command", "frozen proxy"),
        "steer": Channel(
            ("steering_angle_calculated", "steering_angle_calculated_sign"),
            "rad",
            "front",
            f"signed degrees / {road_test.STEERING_RATIO}, proxy",
        ),
    }
    for name, values in zip(("throttle", "brake", "steer"), u.T):
        samples[name] = values
    return Replay(
        samples,
        channels,
        {
            "clock": "vehicle_speed us, common span, latest <=15 ms, no lookahead",
            "frame": "bus x/y/z taken as model axes, installation unverified",
            "raw_units": UNITS,
            "pedal_map": asdict(p0.FROZEN),
            "trim": {
                name: [
                    int(np.sum(a[:, 0] < d.time_us[0])),
                    int(np.sum(a[:, 0] > d.time_us[-1])),
                ]
                for name, a in raw.items()
            },
        },
    )


def velocity_at(x, y, yaw, dx, dy):
    """Body-frame velocity translated by a source-to-target vector in metres."""
    return x - yaw * dy, y + yaw * dx


def check_cog(x, y, yaw, speed, beta):
    # Compare velocity vectors, not speed magnitudes. Allow 5 mm arm uncertainty
    # (parameter.m versus the more precise export) plus floating point roundoff.
    vx, vy = velocity_at(x, y, yaw, 2.395, -0.159)
    ux, uy = speed * np.cos(beta), speed * np.sin(beta)
    error = np.hypot(ux - vx, uy - vy)
    bad = error > 0.005 * abs(yaw) + 1e-10
    # Check the algebraic dependency on *all* native samples. This is a
    # diagnostic identity, never a correction fitted to the replay.
    i = int(np.argmax(abs(yaw)))
    if abs(yaw[i]) < 1e-8 and not bad.any():
        return {"status": "insufficient yaw excitation", "peak_mps": float(error.max())}
    if yaw[i] == 0:
        return {"status": "inconsistent", "peak_mps": float(error.max())}
    kx, ky = (ux[i] - x[i]) / yaw[i], (uy[i] - y[i]) / yaw[i]
    residual = np.hypot(ux - x - kx * yaw, uy - y - ky * yaw)
    return {
        "status": "inconsistent" if bad.any() else "consistent",
        "shared_identity": bool(residual.max() < 1e-10),
        "velocity_coefficients_m": [float(kx), float(ky)],
        "identity_peak_mps": float(residual.max()),
        "violations": int(bad.sum()),
        "peak_mps": float(error.max()),
        "beta_interpretation": "radians inferred from vector identity, suffix ambiguous",
    }


def ioniq(record):
    """Read native KIT timeseries. Optional derived data never supply replay inputs."""
    roots = ("v_x_cor_mps", "v_y_cor_mps", "w_z_cor_radps")
    required = (*roots, "delta_stm_rad", "a_y_ra_mps2")
    optional = ("v_cog_mps", "beta_cog_mps")
    fields = set(record.dtype.names)
    raw = {}
    t = None
    for name in (*required, *optional):
        if name not in fields:
            if name in required:
                raise ValueError(f"Missing {name}")
            continue
        props = record[name].properties
        clock = props["TimeInfo"].properties["Time_"].ravel()
        if t is None:
            t = clock
            if not len(t) or not np.isfinite(t).all() or np.any(np.diff(t) <= 0):
                raise ValueError("Invalid KIT clock")
        if not np.array_equal(clock, t):
            raise ValueError(f"Unaligned {name}")
        raw[name] = props["Data_"].ravel()
        if raw[name].shape != t.shape or not np.isfinite(raw[name]).all():
            raise ValueError(f"Invalid {name}")
    x, y, r = (raw[k] for k in roots)
    vx, vy = velocity_at(x, y, r, 2.395, -0.159)
    derived = {"status": "missing", "absent": sorted(set(optional) - fields)}
    if not derived["absent"]:
        derived = check_cog(x, y, r, *(raw[k] for k in optional))
    channels = {
        "vx": Channel((roots[0], roots[2]), "m/s", "CG", "Correvit to CG"),
        "vy": Channel((roots[1], roots[2]), "m/s", "CG", "Correvit to CG"),
        "yaw": Channel(
            (roots[2],), "rad/s", "Correvit", "endpoint, also input ancestor"
        ),
        "steer": Channel((required[3],), "rad", "front", "single-track equivalent"),
        "ay": Channel(
            (required[4],), "m/s²", "rear axle", "endpoint vs interval proxy"
        ),
        "cog_export": Channel(
            roots if derived.get("shared_identity") else optional,
            "m/s",
            "CG",
            "derived only, " + derived["status"],
        ),
    }
    samples = {
        "t": t,
        "vx": vx,
        "vy": vy,
        "yaw": r,
        "steer": raw[required[3]],
        "ay": raw[required[4]],
    }
    return Replay(
        {k: v[::20] for k, v in samples.items()},
        channels,
        {
            "clock": "Time_ seconds, native clocks equal, stride 20, measured dt",
            "frame": "ISO 8855 x forward y left, Correvit to CG (2.395,-0.159) m",
            "native_count": len(t),
            "raw_units": dict(zip(required, ("m/s", "m/s", "rad/s", "rad", "m/s²"))),
            "export_fields": optional,
            "export_check": derived,
        },
    )
