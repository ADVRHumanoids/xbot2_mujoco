import math

import pytest

from xbot2_py_mujoco.sensor_utils import (
    RateSchedule, check_frame, check_rate, check_topic, check_unique_topics, parse_bool,
)


@pytest.mark.parametrize('topic', ['imu', '/imu', '/robot/imu_0', '_a/b1'])
def test_check_topic_accepts_valid(topic):
    check_topic(topic, 'X')


@pytest.mark.parametrize('topic', ['', '/', '1a', 'a//b', 'a/', 'a b', '/a-b'])
def test_check_topic_rejects_invalid(topic):
    with pytest.raises(ValueError, match='X topic'):
        check_topic(topic, 'X')


def test_check_frame():
    check_frame('base_link', 'X')
    for frame in ('', '/base', 'a b'):
        with pytest.raises(ValueError, match='X frame'):
            check_frame(frame, 'X')


@pytest.mark.parametrize('rate', [0, -1.0, math.nan, math.inf, True])
def test_check_rate_rejects(rate):
    with pytest.raises(ValueError, match='X rate'):
        check_rate(rate, 'X')


def test_check_rate_accepts():
    check_rate(200.0, 'X')


def test_check_unique_topics_ignores_leading_slash():
    class Cfg:
        def __init__(self, topic):
            self.topic = topic
    check_unique_topics([Cfg('/a'), Cfg('b')], 'X')
    with pytest.raises(ValueError, match='Duplicate X topic: a'):
        check_unique_topics([Cfg('/a'), Cfg('a')], 'X')


@pytest.mark.parametrize('value, expected', [
    ('true', True), ('True', True), ('1', True), ('false', False), ('FALSE', False), ('0', False),
])
def test_parse_bool(value, expected):
    assert parse_bool(value, 'X') is expected


def test_parse_bool_rejects():
    with pytest.raises(ValueError, match='X must be true or false'):
        parse_bool('yes', 'X')


def _ticks(rate, timestep, steps):
    schedule = RateSchedule(rate, timestep)
    time, due = 0.0, []
    for _ in range(steps):
        if schedule.due(time):
            due.append(time)
        time += timestep  # a sum of steps, as the simulation's clock
    return due


def test_rate_schedule_fires_once_per_period():
    due = _ticks(rate=100.0, timestep=0.002, steps=500)  # 1 s
    assert len(due) == 100
    assert due[0] == 0.0
    assert all(b - a == pytest.approx(0.01, abs=1e-9) for a, b in zip(due, due[1:]))


def test_rate_schedule_rate_above_step_rate_fires_every_step():
    assert len(_ticks(rate=1000.0, timestep=0.01, steps=10)) == 10


def test_rate_schedule_resyncs_when_time_goes_back():
    schedule = RateSchedule(10.0, 0.001)
    assert schedule.due(5.0)
    assert not schedule.due(5.05)
    assert schedule.due(0.0)  # reset: due immediately, the period restarts there
    assert not schedule.due(0.05)
