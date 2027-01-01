"""Free rollout and cross-recording evaluation of IDM time headway."""

import csv
import json
import math
from itertools import groupby
from pathlib import Path

import numpy as np

from vehicle_dynamics_toolkit.following import DEFAULT_HEADWAY_S, acc_simulation

# global_time - 100 * frame_id for the three US-101 recording sessions.
# Each extraction covers only frames up to 250 (see lab.prepare).
SESSION_ORIGINS_MS = (1118846978900, 1118847842000, 1118848757000)
HEADWAYS_S = tuple(i / 10 for i in range(6, 31))


def _rollout(t, leader, initial_speed, initial_gap, headway_s):
    """Inputs deliberately exclude follower measurements after initialization."""
    sim = acc_simulation(
        list(zip(t, leader * 3.6)),
        initial_speed * 3.6,
        initial_gap,
        dt=0.1,
        headway_s=headway_s,
    )
    prediction = np.column_stack((np.asarray(sim["follower_kmh"]) / 3.6, sim["gap_m"]))
    if not np.isfinite(prediction).all():
        raise ValueError("Non-finite IDM prediction")
    return prediction, sim["collision_s"]


def replay():
    with (Path(__file__).parent / "data/us101.csv").open() as f:
        for key, rows in groupby(
            csv.DictReader(f), lambda r: (r["start_ms"], r["ego"], r["lead"])
        ):
            t, lead, ego, gap = np.array(
                [
                    [float(r[k]) for k in ("t", "leader_mps", "ego_mps", "gap_m")]
                    for r in rows
                ]
            ).T
            if (
                len(t) != 101
                or not np.allclose(t, np.arange(101) / 10)
                or not np.isfinite([lead, ego, gap]).all()
            ):
                raise ValueError(key)
            pred, collision = _rollout(t, lead, ego[0], gap[0], DEFAULT_HEADWAY_S)
            # Constant-speed ego with identical leader motion.
            baseline = (
                gap[0] + np.r_[0, np.cumsum(0.05 * (lead[1:] + lead[:-1]))] - ego[0] * t
            )
            trace = np.column_stack(
                [t, lead, ego, pred[:, 0], gap, pred[:, 1], baseline]
            )
            if not np.isfinite(trace).all():
                raise ValueError(key)
            yield "-".join(key), trace, collision


def scores(trace):
    _, _, v, p, g, d, b = trace[1:].T
    result = {}
    for label, err in [
        ("speed", p - v),
        ("gap", d - g),
        ("constant_speed", trace[0, 2] - v),
        ("baseline_gap", b - g),
    ]:
        result[label] = [
            math.sqrt(np.mean(err**2)),
            float(np.mean(abs(err))),
            float(np.mean(err)),
        ]
    return result


def aggregate(runs):
    # Equal durations: pooled RMS is the quadratic mean of episode RMS values.
    individual = [scores(trace) for _, trace, _ in runs]
    result = {}
    for name in individual[0]:
        rms, mae, bias = np.array([r[name] for r in individual]).T
        result[name] = [
            float(np.sqrt(np.mean(rms**2))),
            float(mae.mean()),
            float(bias.mean()),
        ]
    return result


def _session(key):
    start = int(key.split("-")[0])
    for session, origin in enumerate(SESSION_ORIGINS_MS, start=1):
        elapsed = start - origin
        if 0 <= elapsed <= 15_000 and elapsed % 100 == 0:
            return session
    raise ValueError(f"Unknown recording or incomplete 10 s window: {key}")


def _predict(trace, headway_s):
    return _rollout(trace[:, 0], trace[:, 1], trace[0, 2], trace[0, 4], headway_s)[0]


def _fit(training):
    """Minimize pooled training gap RMSE, breaking ties toward the default."""

    def objective(headway_s):
        residuals = [
            _predict(trace, headway_s)[1:, 1] - trace[1:, 4] for trace in training
        ]
        rmse = math.sqrt(np.mean(np.square(residuals)))
        return rmse, abs(headway_s - DEFAULT_HEADWAY_S), headway_s

    error, _, headway = min(map(objective, HEADWAYS_S))
    return headway, error


def _metrics(pairs):
    truth = np.stack([a[1:] for a, _ in pairs])
    fitted = np.stack([b[1:] for _, b in pairs])
    speed, gap = truth[:, :, 2], truth[:, :, 4]
    default_gap = truth[:, :, 5] - gap
    fitted_gap = fitted[:, :, 1] - gap
    wins = np.mean(fitted_gap**2, axis=1) < np.mean(default_gap**2, axis=1)

    def rmse(errors):
        return math.sqrt(np.mean(errors**2))

    return {
        "n": len(pairs),
        "default_gap_rmse_m": rmse(default_gap),
        "fitted_gap_rmse_m": rmse(fitted_gap),
        "baseline_gap_rmse_m": rmse(truth[:, :, 6] - gap),
        "default_speed_rmse_mps": rmse(truth[:, :, 3] - speed),
        "fitted_speed_rmse_mps": rmse(fitted[:, :, 0] - speed),
        "baseline_speed_rmse_mps": rmse(
            np.array([a[0, 2] for a, _ in pairs])[:, None] - speed
        ),
        "fitted_wins": int(wins.sum()),
        "fitted_overlaps": int(np.any(fitted[:, :, 1] <= 0, axis=1).sum()),
    }


def cross_validate(episodes):
    """Leave one US-101 recording out. Only training gaps select the headway."""
    traces, sessions = {}, {}
    for key, trace, _ in episodes:
        if (
            key in traces
            or trace.shape != (101, 7)
            or not np.isfinite(trace).all()
            or not np.allclose(trace[:, 0], np.arange(101) / 10)
        ):
            raise ValueError(f"Duplicate or malformed episode: {key}")
        traces[key] = trace
        sessions[key] = _session(key)
    if len(set(sessions.values())) != len(SESSION_ORIGINS_MS):
        raise ValueError("All three recording sessions are required")

    fitted, folds = {}, []
    for session in sorted(set(sessions.values())):
        train = [traces[k] for k in sorted(traces) if sessions[k] != session]
        test = [k for k in sorted(traces) if sessions[k] == session]
        headway, train_error = _fit(train)
        for k in test:
            fitted[k] = _predict(traces[k], headway)
        folds.append(
            {
                "session": session,
                "train_n": len(train),
                "test_n": len(test),
                "headway_s": headway,
                "train_gap_rmse_m": train_error,
                **_metrics([(traces[k], fitted[k]) for k in test]),
            }
        )
    return {
        "default_headway_s": DEFAULT_HEADWAY_S,
        "folds": folds,
        "pooled": _metrics([(traces[k], fitted[k]) for k in sorted(traces)]),
        "episode_session": sessions,
        "predictions": {k: v.tolist() for k, v in fitted.items()},
    }


if __name__ == "__main__":
    report = cross_validate(replay())
    print(
        json.dumps(
            {k: report[k] for k in ("folds", "pooled")}, indent=2, allow_nan=False
        )
    )
