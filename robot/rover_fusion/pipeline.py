"""From raw phone samples to a rover trajectory.

The same class serves live operation and offline replay, so a recorded run can
be reprocessed exactly. It moves through three phases:

1. ``settling``   wait until the phone lies still on the robot;
2. ``calibrating`` average the still samples to find gravity and gyro bias;
3. ``running``    level the IMU, run the EKF and apply motion constraints.
"""

from collections import deque
from dataclasses import dataclass, field

import numpy as np

from .rover_ekf import RoverEKF, RoverNoise

METRES_PER_DEGREE = 111_320.0


@dataclass
class PipelineConfig:
    mount_yaw_deg: float = -90.0        # robot forward axis, seen from the phone x axis
    settle_time: float = 5.0            # s, ignored while the phone is being placed
    window: int = 50                    # samples (about 1 s)
    still_accel_std: float = 0.06       # m/s^2
    still_rate: float = 0.04            # rad/s
    still_accel_mean: float = 0.12      # m/s^2, rejects steady acceleration
    turn_rate: float = 0.5              # rad/s
    turns_on_the_spot: bool = True      # no translation while turning
    min_speed_nhc: float = 0.05         # m/s
    use_gnss: bool = False              # fuse GNSS position when it is informative
    gnss_max_accuracy: float = 5.0      # m, reported one-sigma accuracy limit
    initial_heading_deg: float = 0.0    # heading of the robot at the start
    noise: RoverNoise = field(default_factory=RoverNoise)


class RoverPipeline:
    def __init__(self, config=None):
        self.cfg = config or PipelineConfig()
        self.ekf = RoverEKF(self.cfg.noise)
        self.ekf.x[2] = np.radians(self.cfg.initial_heading_deg)
        self.phase = "settling"
        self.moving = False
        self._t0 = None
        self._t = None
        self._raw = deque(maxlen=self.cfg.window)      # raw accel and gyro
        self._level = deque(maxlen=self.cfg.window)    # levelled accel and yaw rate
        self._origin = None
        self._last_fix = None

    def process(self, sample):
        """Consume one PhoneSample. Returns the state vector once running, else None."""
        t = sample.timestamp
        if self._t0 is None:
            self._t0 = t
        dt = 0.0 if self._t is None else min(max(t - self._t, 0.0), 0.25)
        self._t = t
        accel, gyro = np.asarray(sample.accel, float), np.asarray(sample.gyro, float)

        if self.phase != "running":
            self._raw.append(np.concatenate([accel, gyro]))
            if t - self._t0 >= self.cfg.settle_time and self._raw_is_still():
                self._calibrate()
            return None

        a_body, yaw_rate = self._to_body(accel, gyro)
        self.ekf.predict(dt, a_body, yaw_rate)
        self._level.append([a_body[0], a_body[1], yaw_rate])
        self._apply_constraints(yaw_rate)
        if self.cfg.use_gnss:
            self._fuse_gnss(sample)
        return self.ekf.x.copy()

    # -- calibration and levelling -----------------------------------------
    def _raw_is_still(self):
        if len(self._raw) < self.cfg.window:
            return False
        w = np.asarray(self._raw)
        return (w[:, :3].std(axis=0).max() < self.cfg.still_accel_std
                and np.abs(w[:, 3:]).max() < self.cfg.still_rate)

    def _calibrate(self):
        """Core Motion reports gravity as a downward vector, so rest means 'down'."""
        mean = np.asarray(self._raw).mean(axis=0)
        self.gravity, self.gyro_bias = mean[:3], mean[3:]
        down = self.gravity / np.linalg.norm(self.gravity)
        x_axis = np.array([1.0, 0.0, 0.0]) - down[0] * down
        x_axis /= np.linalg.norm(x_axis)
        y_axis = np.cross(down, x_axis)
        yaw = np.radians(self.cfg.mount_yaw_deg)
        forward = np.cos(yaw) * x_axis + np.sin(yaw) * y_axis
        right = np.cross(down, forward)
        self._to_level = np.vstack([forward, right, down])
        self.phase = "running"

    def _to_body(self, accel, gyro):
        """Remove gravity and gyro bias; return forward/right acceleration and yaw rate."""
        a = self._to_level @ (accel - self.gravity)
        return a[:2], float(self._to_level[2] @ (gyro - self.gyro_bias))

    # -- constraints --------------------------------------------------------
    def _apply_constraints(self, yaw_rate):
        cfg = self.cfg
        still = False
        if len(self._level) == cfg.window:
            w = np.asarray(self._level)
            still = (w[:, :2].std(axis=0).max() < cfg.still_accel_std
                     and np.abs(w[:, :2].mean(axis=0)).max() < cfg.still_accel_mean
                     and np.abs(w[:, 2]).max() < cfg.still_rate)
        self.moving = not still
        if still:
            self.ekf.constrain_zero_velocity()
            self.ekf.constrain_zero_rate(yaw_rate)
        elif cfg.turns_on_the_spot and abs(yaw_rate) > cfg.turn_rate:
            self.ekf.constrain_zero_velocity()
        elif self.ekf.speed > cfg.min_speed_nhc:
            self.ekf.constrain_lateral_motion()

    # -- GNSS ---------------------------------------------------------------
    def _fuse_gnss(self, sample):
        fix = (sample.latitude, sample.longitude)
        if None in fix or fix == self._last_fix:
            return
        self._last_fix = fix
        accuracy = sample.gps_accuracy or np.inf
        if accuracy <= 0 or accuracy > self.cfg.gnss_max_accuracy:
            return
        if self._origin is None:
            self._origin = fix
        north = (fix[0] - self._origin[0]) * METRES_PER_DEGREE
        east = (fix[1] - self._origin[1]) * METRES_PER_DEGREE * np.cos(np.radians(self._origin[0]))
        self.ekf.update_position([north, east], accuracy)
