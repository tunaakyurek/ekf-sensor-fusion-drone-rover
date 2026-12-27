"""Tests for message parsing, waypoint following and replay of recorded runs."""

import json
from pathlib import Path

import numpy as np
import pytest

from replay import replay
from rover_fusion.phone_stream import JsonStream, parse_sample
from rover_fusion.waypoints import WaypointFollower, square

RAW = Path(__file__).resolve().parents[2] / "data" / "robot" / "raw"


def test_sensorlog_fields_are_converted_to_si():
    sample = parse_sample({
        "accelerometerAccelerationX": "0", "accelerometerAccelerationY": 0, "accelerometerAccelerationZ": -1,
        "gyroRotationX": 0.1, "gyroRotationY": 0.2, "gyroRotationZ": 0.3,
        "locationLatitude": 60.18, "motionTimestamp_sinceReboot": 12.5})
    assert sample.accel == (0.0, 0.0, -9.81)
    assert sample.gyro == (0.1, 0.2, 0.3)
    assert sample.timestamp == 12.5 and sample.latitude == 60.18


def test_incomplete_imu_is_rejected():
    assert parse_sample({"accel_x": 1.0, "gyro_x": 0.0}) is None


def test_json_objects_split_over_packets():
    text = json.dumps({"a": 1}) + json.dumps({"b": {"c": "}"}})
    stream, out = JsonStream(), []
    for i in range(0, len(text), 5):
        out += stream.feed(text[i:i + 5].encode())
    assert out == [{"a": 1}, {"b": {"c": "}"}}]


def test_follower_drives_a_square():
    state, follower, dt = np.zeros(3), WaypointFollower(square(1.0)), 0.05
    for _ in range(4000):
        cmd = follower.command(state)
        state += dt * np.array([cmd.speed * np.cos(state[2]), cmd.speed * np.sin(state[2]), cmd.yaw_rate])
        if follower.finished:
            break
    assert follower.finished
    assert np.hypot(state[0], state[1]) < 0.15


@pytest.mark.parametrize("name", ["20250915_132938", "20250916_113759"])
def test_square_run_returns_to_its_start(name):
    _, x, _ = replay(RAW / f"{name}.csv")
    assert np.hypot(x[-1, 0], x[-1, 1]) < 0.25


def test_replay_is_deterministic():
    first = replay(RAW / "20250916_113759.csv")[1]
    second = replay(RAW / "20250916_113759.csv")[1]
    assert np.array_equal(first, second)
