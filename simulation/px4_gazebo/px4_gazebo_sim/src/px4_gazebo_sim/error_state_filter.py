"""Error-state Kalman filter for a multirotor with an IMU and GNSS.

Nominal state: position, velocity (east-north-up), attitude quaternion,
accelerometer bias, gyro bias. The filter estimates the 15-element error
[dp, dv, dtheta, db_a, db_g], where dtheta is a rotation vector in the body
frame: q_true = q * exp(dtheta). ``docs/technical_report.pdf`` has the equations.
"""

from dataclasses import dataclass

import numpy as np

from . import so3

GRAVITY = np.array([0.0, 0.0, -9.81])    # m/s^2, east-north-up


@dataclass
class FilterNoise:
    """Noise densities, one-sigma measurement noise and initial uncertainty (SI units)."""

    accel: float = 0.6             # m/s^2/sqrt(Hz); covers the 50 Hz sampling of the IMU stream
    gyro: float = 0.03             # rad/s/sqrt(Hz)
    accel_bias: float = 1e-3       # m/s^2/sqrt(s)
    gyro_bias: float = 1e-5        # rad/s/sqrt(s)
    position_xy: float = 0.05      # m, GNSS
    position_z: float = 0.075      # m, GNSS
    velocity: float = 0.20         # m/s, GNSS
    altitude: float = 0.50         # m, barometer
    gnss_delay: float = 0.08       # s, age of a GNSS fix on arrival
    initial: tuple = (0.3, 0.5, 0.05, 0.2, 0.01)   # sigma of dp, dv, dtheta, db_a, db_g


class ErrorStateFilter:
    """Predict with every IMU sample, correct with every aiding sensor."""

    GATE = {1: 10.83, 3: 16.27}    # chi-square, 99.9 %
    MAX_REJECTIONS = 5             # then accept, so that the filter can recover

    def __init__(self, position, velocity, quaternion, noise=None, reject_outliers=False):
        self.reject_outliers = reject_outliers
        self.noise = noise or FilterNoise()
        self.p = np.array(position, float)
        self.v = np.array(velocity, float)
        self.q = np.array(quaternion, float) / np.linalg.norm(quaternion)
        self.b_a = np.zeros(3)
        self.b_g = np.zeros(3)
        self.P = np.diag(np.repeat(np.square(self.noise.initial), 3))
        self._rejected = {}

    # -- prediction ---------------------------------------------------------
    def predict(self, accel, gyro, dt):
        """Propagate by one IMU sample: specific force and body rates in the body frame."""
        if dt <= 0.0:
            return
        f = np.asarray(accel, float) - self.b_a
        w = np.asarray(gyro, float) - self.b_g
        C = so3.matrix(self.q)
        a = C @ f + GRAVITY

        F = np.eye(15)
        F[0:3, 3:6] = dt * np.eye(3)
        F[3:6, 6:9] = -dt * C @ so3.skew(f)
        F[3:6, 9:12] = -dt * C
        F[6:9, 6:9] -= dt * so3.skew(w)
        F[6:9, 12:15] = -dt * np.eye(3)
        n = self.noise
        Q = dt * np.diag(np.repeat(np.square([0.0, n.accel, n.gyro, n.accel_bias, n.gyro_bias]), 3))

        self.p += dt * self.v + 0.5 * dt**2 * a
        self.v += dt * a
        self.q = so3.multiply(self.q, so3.exp(dt * w))
        self.q /= np.linalg.norm(self.q)
        self.P = F @ self.P @ F.T + Q
        self.P = 0.5 * (self.P + self.P.T)

    # -- corrections --------------------------------------------------------
    def update_position(self, position):
        """GNSS position. The fix describes where the vehicle was ``gnss_delay`` ago."""
        n = self.noise
        H = np.zeros((3, 15))
        H[:, 0:3] = np.eye(3)
        H[:, 3:6] = -n.gnss_delay * np.eye(3)
        innovation = np.asarray(position, float) - (self.p - n.gnss_delay * self.v)
        return self._update("position", innovation, H,
                            np.square([n.position_xy, n.position_xy, n.position_z]))

    def update_velocity(self, velocity):
        """GNSS velocity."""
        H = np.zeros((3, 15))
        H[:, 3:6] = np.eye(3)
        return self._update("velocity", np.asarray(velocity, float) - self.v, H,
                            np.full(3, self.noise.velocity**2))

    def update_altitude(self, altitude):
        """Barometric altitude above the starting point."""
        H = np.zeros((1, 15))
        H[0, 2] = 1.0
        return self._update("altitude", np.array([altitude - self.p[2]]), H,
                            np.array([self.noise.altitude**2]))

    def _update(self, source, innovation, H, variances):
        """Gate, correct and inject. Returns the normalised innovation squared and acceptance."""
        R = np.diag(variances)
        S = H @ self.P @ H.T + R
        nis = float(innovation @ np.linalg.solve(S, innovation))
        if self.reject_outliers and nis > self.GATE[len(innovation)]:
            self._rejected[source] = self._rejected.get(source, 0) + 1
            if self._rejected[source] <= self.MAX_REJECTIONS:
                return nis, False
        self._rejected[source] = 0

        K = np.linalg.solve(S, H @ self.P).T
        dx = K @ innovation
        self.p += dx[0:3]
        self.v += dx[3:6]
        self.q = so3.multiply(self.q, so3.exp(dx[6:9]))
        self.q /= np.linalg.norm(self.q)
        self.b_a += dx[9:12]
        self.b_g += dx[12:15]
        A = np.eye(15) - K @ H
        self.P = A @ self.P @ A.T + K @ R @ K.T          # Joseph form
        self.P = 0.5 * (self.P + self.P.T)
        return nis, True

    # -- output -------------------------------------------------------------
    @property
    def sigma(self):
        """Predicted standard deviation of the 15 error states."""
        return np.sqrt(np.diag(self.P))
