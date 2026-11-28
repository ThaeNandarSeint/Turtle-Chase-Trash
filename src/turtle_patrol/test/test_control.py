"""Unit tests for turtle_patrol.control (run with `colcon test` or `pytest`)."""

import math
from types import SimpleNamespace

import pytest

from turtle_patrol.control import (
    clamp, distance, nearest, normalize_angle, p_control)


@pytest.mark.parametrize('angle, expected', [
    (0.0, 0.0),
    (math.pi / 2, math.pi / 2),
    (3 * math.pi / 2, -math.pi / 2),
    (-3 * math.pi / 2, math.pi / 2),
    (2 * math.pi, 0.0),
    (5 * math.pi, math.pi),
    (-math.pi, math.pi),  # the range is (-pi, pi]
])
def test_normalize_angle(angle, expected):
    assert normalize_angle(angle) == pytest.approx(expected)


def test_normalize_angle_always_in_range():
    for i in range(-100, 101):
        a = normalize_angle(i * 0.37)
        assert -math.pi < a <= math.pi


def test_distance():
    assert distance(0, 0, 3, 4) == pytest.approx(5.0)
    assert distance(1, 1, 1, 1) == 0.0


def test_clamp():
    assert clamp(5, 0, 2) == 2
    assert clamp(-5, 0, 2) == 0
    assert clamp(1, 0, 2) == 1


GAINS = dict(linear_gain=1.0, angular_gain=4.0, max_speed=2.0)


def test_p_control_target_straight_ahead():
    lin, ang = p_control(0, 0, 0, 1, 0, **GAINS)
    assert lin == pytest.approx(1.0)  # gain * distance
    assert ang == pytest.approx(0.0)


def test_p_control_limits_speed():
    lin, _ = p_control(0, 0, 0, 100, 0, **GAINS)
    assert lin == pytest.approx(GAINS['max_speed'])


def test_p_control_turns_left_toward_target_on_left():
    lin, ang = p_control(0, 0, 0, 0, 1, **GAINS)  # target 90 degrees left
    assert ang > 0
    assert lin == pytest.approx(0.0, abs=1e-9)  # cos(90 deg) = 0


def test_p_control_turns_right_toward_target_on_right():
    _, ang = p_control(0, 0, 0, 0, -1, **GAINS)
    assert ang < 0


def test_p_control_does_not_drive_backwards():
    lin, ang = p_control(0, 0, 0, -5, 0.01, **GAINS)  # target behind
    assert lin == 0.0
    assert abs(ang) == pytest.approx(2 * GAINS['max_speed'])  # turn rate limited


def test_p_control_at_target_stops():
    lin, ang = p_control(2, 2, 1.0, 2, 2, **GAINS)
    assert lin == pytest.approx(0.0)


def test_p_control_min_speed_floor():
    lin, _ = p_control(0, 0, 0, 0.01, 0, min_speed=0.5, **GAINS)
    assert lin == pytest.approx(0.5)  # gain * 0.01 would be only 0.01


def test_p_control_min_speed_never_exceeds_max():
    lin, _ = p_control(0, 0, 0, 0.01, 0, min_speed=10.0, **GAINS)
    assert lin == pytest.approx(GAINS['max_speed'])


def test_nearest():
    items = [SimpleNamespace(name='a', x=5, y=5),
             SimpleNamespace(name='b', x=1, y=1),
             SimpleNamespace(name='c', x=9, y=0)]
    assert nearest(0, 0, items).name == 'b'
    assert nearest(9, 1, items).name == 'c'


def test_nearest_empty():
    assert nearest(0, 0, []) is None
