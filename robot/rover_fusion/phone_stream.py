"""Receive and parse the sensor stream of an iPhone.

The phone sends one JSON object per sample over UDP or TCP. The field names
follow the SensorLog app; short generic names (``accel_x``, ``gps_lat``) work
as well, which is the format of the recorded CSV files.
"""

import csv
import json
import socket
import time
from dataclasses import dataclass
from typing import Iterator, Optional, Tuple

STANDARD_GRAVITY = 9.81       # Core Motion reports acceleration in units of g

Vector = Tuple[float, float, float]


@dataclass
class PhoneSample:
    """One time-stamped sample in SI units, device frame."""

    timestamp: float                       # s
    accel: Vector                          # m/s^2, gravity included
    gyro: Vector                           # rad/s
    mag: Optional[Vector] = None           # microtesla
    latitude: Optional[float] = None       # deg
    longitude: Optional[float] = None      # deg
    gps_accuracy: Optional[float] = None   # m, reported horizontal accuracy
    gps_speed: Optional[float] = None      # m/s, negative when invalid
    gps_course: Optional[float] = None     # deg from north, negative when invalid
    pressure: Optional[float] = None       # kPa
    altitude: Optional[float] = None       # m, relative


def _number(record, *names):
    """First parseable value among several possible field names."""
    for name in names:
        value = record.get(name)
        if value in (None, ""):
            continue
        try:
            return float(value)
        except (TypeError, ValueError):
            continue
    return None


def _vector(record, pattern, axes="XYZ"):
    values = tuple(_number(record, pattern.format(a)) for a in axes)
    return None if None in values else values


def parse_sample(record) -> Optional[PhoneSample]:
    """Convert one JSON object or CSV row; return None if the IMU is incomplete."""
    accel = _vector(record, "accelerometerAcceleration{}")
    if accel is None:
        gravity = _vector(record, "motionGravity{}")
        user = _vector(record, "motionUserAcceleration{}")
        if gravity and user:
            accel = tuple(g + u for g, u in zip(gravity, user))
    if accel is not None:
        accel = tuple(STANDARD_GRAVITY * a for a in accel)
    else:
        accel = _vector(record, "accel_{}", "xyz")

    gyro = (_vector(record, "gyroRotation{}") or _vector(record, "motionRotationRate{}")
            or _vector(record, "gyro_{}", "xyz"))
    if accel is None or gyro is None:
        return None

    timestamp = _number(record, "timestamp", "motionTimestamp_sinceReboot",
                        "accelerometerTimestamp_sinceReboot", "gyroTimestamp_sinceReboot")
    return PhoneSample(
        timestamp=time.time() if timestamp is None else timestamp,
        accel=accel,
        gyro=gyro,
        mag=_vector(record, "magnetometer{}") or _vector(record, "mag_{}", "xyz"),
        latitude=_number(record, "locationLatitude", "gps_lat", "lat"),
        longitude=_number(record, "locationLongitude", "gps_lon", "lon", "lng"),
        gps_accuracy=_number(record, "locationHorizontalAccuracy", "gps_accuracy"),
        gps_speed=_number(record, "locationSpeed", "gps_speed", "speed"),
        gps_course=_number(record, "locationCourse", "gps_course", "course"),
        pressure=_number(record, "altimeterPressure", "pressure"),
        altitude=_number(record, "altimeterRelativeAltitude", "altitude"),
    )


class JsonStream:
    """Reassemble JSON objects that arrive split over several packets."""

    def __init__(self, limit=1 << 16):
        self._decoder = json.JSONDecoder()
        self._text = ""
        self._limit = limit

    def feed(self, data: bytes) -> list:
        self._text += data.decode("utf-8", errors="ignore")
        objects = []
        while True:
            start = self._text.find("{")
            if start < 0:
                self._text = ""
                break
            try:
                obj, end = self._decoder.raw_decode(self._text, start)
            except json.JSONDecodeError:
                self._text = self._text[start:]
                if len(self._text) > self._limit:       # give up on a damaged object
                    self._text = self._text[1:]
                    continue
                break
            objects.append(obj)
            self._text = self._text[end:]
        return objects


def listen(port=5555, protocol="udp", host="0.0.0.0", stop=lambda: False) -> Iterator[PhoneSample]:
    """Yield samples from the network until ``stop()`` returns True."""
    kind = socket.SOCK_DGRAM if protocol == "udp" else socket.SOCK_STREAM
    with socket.socket(socket.AF_INET, kind) as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind((host, port))
        sock.settimeout(0.5)
        if protocol == "udp":
            yield from _drain(lambda: sock.recvfrom(65535)[0], stop)
            return
        sock.listen(1)
        while not stop():
            try:
                client, _ = sock.accept()
            except socket.timeout:
                continue
            with client:
                client.settimeout(0.5)
                yield from _drain(lambda: client.recv(65535), stop, end_on_empty=True)


def _drain(receive, stop, end_on_empty=False):
    stream = JsonStream()
    while not stop():
        try:
            data = receive()
        except socket.timeout:
            continue
        if not data and end_on_empty:
            return
        for record in stream.feed(data):
            sample = parse_sample(record)
            if sample is not None:
                yield sample


def read_log(path) -> Iterator[PhoneSample]:
    """Yield samples from a recorded CSV file, with time starting at zero."""
    with open(path, newline="") as handle:
        start = None
        for row in csv.DictReader(handle):
            sample = parse_sample(row)
            if sample is None:
                continue
            if start is None:
                start = sample.timestamp
            sample.timestamp -= start
            yield sample
