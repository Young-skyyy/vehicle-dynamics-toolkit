import json

import numpy as np

from lab.creep import BASE, RESPONSE
from lab.hysteresis import MAP, PARENT, Rule, Transition, events
from lab.hysteresis_study import FROZEN, predict
from lab.road_test import FIELDS, STEPS, Drive

RULE = Rule(**json.loads(FROZEN.read_text())["rule"])
W = np.r_[BASE["coefficients"], PARENT["gain"]]


def scenario():
    n = 2 * STEPS + 1
    return Drive(
        np.arange(n) * 20000,
        np.zeros((n, len(FIELDS))),
        np.zeros(n),
        np.zeros(n),
        np.zeros(n),
    )


def inputs(d):
    return MAP.prepare(RESPONSE.inputs(d, np.zeros(len(d.pedal))))


def test_same_speed_different_history():
    d = scenario()
    d.pressure_bar[:] = 3
    state = Transition(inputs(d), RULE)
    state.request(0, 0.5, W)
    moving = state.request(1, 0.4, W)
    assert state.rolling
    state.request(2, 0.35, W)
    assert not state.rolling
    assert state.request(3, 0.4, W) < moving
    assert not state.rolling
    state.request(4, 0.5, W)
    assert state.rolling


def test_release_countdown_restarts_and_pedal_unlocks():
    d = scenario()
    d.pressure_bar[[0, 10]] = 10
    d.pedal[30:] = 0.25
    d.pressure_bar[32] = 10
    state = Transition(inputs(d), RULE)
    for i in range(26):
        assert state.request(i, 0.0, W) <= 0
        assert state.locked
    state.request(26, 0.0, W)
    assert not state.locked
    state.request(35, 0.0, W)
    assert not state.locked


def test_reset_disallows_motion_leakage_and_target_feedback():
    d = scenario()
    d.observed[0, 0] = 4
    d.observed[STEPS, 0] = 0.4
    d.pressure_bar[STEPS:] = 3
    pred, log = predict(d, inputs(d), RULE, W)
    assert log[STEPS - 1, 0] == 1
    assert log[STEPS, 0] == 0
    d.observed[np.arange(len(d.time_us)) % STEPS != 0, 0] = 33
    np.testing.assert_array_equal(pred, predict(d, inputs(d), RULE, W)[0])


def test_firm_braking_blocks_torque_floor():
    d = scenario()
    d.pressure_bar[:] = 3
    d.pressure_bar[10] = 6
    state = Transition(inputs(d), RULE)
    state.request(11, 0.7, W)
    assert state.extra == 0
    state.request(111, 0.7, W)
    assert state.extra > 0
    state.request(112, 5.0, W)
    assert state.extra == 0


def test_missing_and_spurious_stops_count():
    y = np.array([[1.0, 0.0], [1.0, 0.2]])
    r = events(y, y[::-1], np.array([[1.0, 2.0], [1.0, 2.0]]), np.ones(2))["stop"]
    assert r["missed"] == r["false"] == 1
    assert r["mae_s"] is None
    assert r["loss_s"] == 4
