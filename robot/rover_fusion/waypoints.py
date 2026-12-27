"""Waypoint following on top of the rover state estimate."""

from dataclasses import dataclass
from typing import List, Tuple

import numpy as np

from .angles import wrap


@dataclass
class Command:
    speed: float        # m/s, forward
    yaw_rate: float     # rad/s


@dataclass
class WaypointFollower:
    """Turn towards the next waypoint, then drive to it."""

    waypoints: List[Tuple[float, float]]
    max_speed: float = 0.3           # m/s
    max_yaw_rate: float = 0.7        # rad/s
    tolerance: float = 0.10          # m
    align_threshold: float = 0.20    # rad, turn on the spot above this error
    k_distance: float = 0.8
    k_heading: float = 1.5
    index: int = 0

    @property
    def finished(self):
        return self.index >= len(self.waypoints)

    def command(self, state) -> Command:
        """Compute a command from the filter state [px, py, theta, ...]."""
        while not self.finished:
            error = np.subtract(self.waypoints[self.index], state[0:2])
            distance = float(np.hypot(*error))
            if distance > self.tolerance:
                break
            self.index += 1
        if self.finished:
            return Command(0.0, 0.0)

        heading_error = float(wrap(np.arctan2(error[1], error[0]) - state[2]))
        yaw_rate = float(np.clip(self.k_heading * heading_error, -self.max_yaw_rate, self.max_yaw_rate))
        if abs(heading_error) > self.align_threshold:
            return Command(0.0, yaw_rate)
        return Command(min(self.k_distance * distance, self.max_speed), yaw_rate)


def square(side: float) -> List[Tuple[float, float]]:
    return [(side, 0.0), (side, side), (0.0, side), (0.0, 0.0)]


def circle(radius: float, points: int = 24) -> List[Tuple[float, float]]:
    """Circle that starts and ends at the origin."""
    a = np.linspace(0.0, 2.0 * np.pi, points + 1)[1:]
    return [(float(radius * np.sin(k)), float(radius * (1.0 - np.cos(k)))) for k in a]
