"""Nine-state extended Kalman filter for three-dimensional motion.

State: [position (3), velocity (3), roll, pitch, yaw], north-east-down frame.
The IMU drives the prediction; GNSS, barometer and heading correct it. The same
filter is evaluated against simulation truth in ``simulation/drone``.
"""

import numpy as np

from .angles import euler_rate_matrix, rotation_matrix, wrap

GRAVITY = np.array([0.0, 0.0, 9.819])     # m/s^2, Espoo


class AerialEKF:
    N = 9

    def __init__(self, q_position=1e-4, q_velocity=1e-3, q_attitude=1e-5):
        self.x = np.zeros(self.N)
        self.P = np.diag(np.square([1.0] * 3 + [0.5] * 3 + [0.05, 0.05, 0.09]))
        self.Q = np.diag([q_position] * 3 + [q_velocity] * 3 + [q_attitude] * 3)

    @staticmethod
    def _model(x, specific_force, rates, dt):
        out = x.copy()
        out[0:3] += dt * x[3:6]
        out[3:6] += dt * (rotation_matrix(*x[6:9]) @ specific_force + GRAVITY)
        out[6:9] += dt * (euler_rate_matrix(x[6], x[7]) @ rates)
        return out

    def predict(self, dt, specific_force, rates):
        """Propagate by one IMU sample (specific force in m/s^2, rates in rad/s)."""
        if dt <= 0.0:
            return
        f, w = np.asarray(specific_force, float), np.asarray(rates, float)
        F = np.eye(self.N)
        F[0:3, 3:6] = dt * np.eye(3)
        step = 1e-6
        for j in (6, 7, 8):       # central differences for the attitude columns
            d = np.zeros(self.N)
            d[j] = step
            F[:, j] = (self._model(self.x + d, f, w, dt) - self._model(self.x - d, f, w, dt)) / (2 * step)
        self.x = self._model(self.x, f, w, dt)
        self.x[6:9] = wrap(self.x[6:9])
        self.P = F @ self.P @ F.T + self.Q * dt
        self.P = 0.5 * (self.P + self.P.T)

    def update_position(self, position, sigma):
        """GNSS position in NED; sigma may be a scalar or one value per axis."""
        H = np.zeros((3, self.N))
        H[:, 0:3] = np.eye(3)
        self._update(np.asarray(position, float) - self.x[0:3], H, np.broadcast_to(sigma, 3))

    def update_altitude(self, altitude, sigma=0.35):
        """Barometric altitude, positive up."""
        H = np.zeros((1, self.N))
        H[0, 2] = -1.0
        self._update(np.array([altitude + self.x[2]]), H, [sigma])

    def update_heading(self, heading, sigma=0.035):
        H = np.zeros((1, self.N))
        H[0, 8] = 1.0
        self._update(np.array([wrap(heading - self.x[8])]), H, [sigma])

    def _update(self, innovation, H, sigma):
        R = np.diag(np.square(np.asarray(sigma, float)))
        S = H @ self.P @ H.T + R
        K = np.linalg.solve(S, H @ self.P).T
        self.x = self.x + K @ innovation
        self.x[6:9] = wrap(self.x[6:9])
        A = np.eye(self.N) - K @ H
        self.P = A @ self.P @ A.T + K @ R @ K.T
        self.P = 0.5 * (self.P + self.P.T)
