"""Physical and evidence checks for paired replay adapters."""

from types import SimpleNamespace

import numpy as np
import pytest

from lab.a2d2_source import UNITS
from lab.replay_inputs import audi, ioniq, velocity_at


@pytest.mark.parametrize("direction", [-1, 1])
def test_moving_sensor(direction):
    # Differentiate a world position trajectory, independent of the adapter.
    t = np.linspace(0, 12, 12001)
    psi = direction * (0.12 * t + 0.3 * np.sin(t))
    yaw = direction * (0.12 + 0.3 * np.cos(t))
    rot = np.exp(1j * psi)
    cg = 6 * t + 0.5 * t * t + 3j * np.sin(t)
    sensor = cg - (2.395 - 0.159j) * rot
    measured = np.gradient(sensor, t) / rot
    vx, vy = velocity_at(measured.real, measured.imag, yaw, 2.395, -0.159)
    expected = (6 + t + 3j * np.cos(t)) / rot
    np.testing.assert_allclose((vx + 1j * vy)[1:-1], expected[1:-1], atol=1e-6, rtol=0)


def kit_record(coeff=None):
    t = np.arange(101) * 0.001
    yaw = np.sin(64 * t)
    x = 10 + t
    y = t - 0.1
    raw = {
        "v_x_cor_mps": x,
        "v_y_cor_mps": y,
        "w_z_cor_radps": yaw,
        "delta_stm_rad": t,
        "a_y_ra_mps2": yaw * 10,
    }
    if coeff is not None:
        v = x + 1j * y + coeff * yaw
        raw.update(v_cog_mps=abs(v), beta_cog_mps=np.angle(v))
    q = np.empty(1, dtype=[(k, object) for k in raw])[0]
    for k, a in raw.items():
        clock = SimpleNamespace(properties={"Time_": t.copy()})
        q[k] = SimpleNamespace(properties={"Data_": a, "TimeInfo": clock})
    return q


@pytest.mark.parametrize(
    ("coeff", "status"),
    [(0.1585 + 2.3975j, "consistent"), (-2.3975 - 0.1585j, "inconsistent")],
)
def test_export_cannot_become_truth_or_change_inputs(coeff, status):
    baseline = ioniq(kit_record())
    assert baseline.audit["export_check"]["status"] == "missing"
    record = ioniq(kit_record(coeff))
    assert record.audit["export_check"]["status"] == status
    for k, values in baseline.samples.items():
        np.testing.assert_array_equal(values, record.samples[k])
    with pytest.raises(ValueError, match="shared raw source"):
        record.independent_truth("cog_export", ["vx"])
    with pytest.raises(ValueError, match="unavailable"):
        record.paired_observations(["cog_export"], ["vx"])
    with pytest.raises(ValueError, match="shared raw source"):
        record.independent_truth("yaw", ["vx"])


def test_native_clock_checked_before_stride():
    raw = kit_record()
    raw["delta_stm_rad"].properties["TimeInfo"].properties["Time_"][1] += 0.0001
    with pytest.raises(ValueError, match="Unaligned"):
        ioniq(raw)


def test_audi_unknown_mount_and_causal_steering():
    t = np.arange(255) * 20000
    raw = {k: np.column_stack((t, np.zeros(len(t)))) for k in UNITS}
    raw["vehicle_speed"][:, 1] = 36
    raw["steering_angle_calculated"][:, 0] += 10000
    raw["steering_angle_calculated"][:, 1] = np.arange(len(t))
    replay = audi(raw)
    assert replay.samples["vx"][0] == 10
    assert replay.samples["steer"][0] == 0
    assert replay.samples["steer"][1] == pytest.approx(np.deg2rad(1) / 15.8)
    assert replay.channels["ay"].point == "unknown"
    with pytest.raises(ValueError, match="no independent"):
        replay.independent_truth("ay", ["vx"])
