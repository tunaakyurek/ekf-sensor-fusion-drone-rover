"""Eight-state extended Kalman filter for planar ground motion.

State: [px, py, theta, vx, vy, b_ax, b_ay, b_w]

Position and velocity are in the local world frame, accelerometer biases are in
the body frame, and theta is the heading. The equations match
``simulation/rover/rover_ekf_predict.m`` and ``docs/technical_report.pdf``.
"""

from dataclasses import dataclass

import numpy as np

from .angles import wrap


@dataclass
class RoverNoise:
    """Process noise densities and one-sigma measurement noise (SI units)."""

    q_accel: float = 0.02         # m^2/s^3
    q_gyro: float = 1e-5          # rad^2/s
    q_accel_bias: float = 1e-6    # (m/s^2)^2/s
    q_gyro_bias: float = 1e-9     # (rad/s)^2/s
    heading: float = 0.20         # rad
    velocity: float = 0.20        # m/s
    lateral_slip: float = 0.05    # m/s, non-holonomic constraint
    zero_velocity: float = 0.02   # m/s
    zero_rate: float = 0.005      # rad/s


class RoverEKF:
    """Planar EKF with GNSS, heading and motion-constraint updates."""

    N = 8

    def __init__(self, noise=None, initial_sigma=None):
        self.noise = noise or RoverNoise()
        self.x = np.zeros(self.N)
        sigma = initial_sigma or [0.05, 0.05, 0.01, 0.02, 0.02, 0.05, 0.05, 0.005]
        self.P = np.diag(np.square(sigma))
        self.yaw_rate = 0.0       # latest bias-corrected yaw rate

    # -- prediction ---------------------------------------------------------
    def predict(self, dt, accel, gyro):
        """Propagate by one IMU sample: body acceleration [m/s^2], yaw rate [rad/s]."""
        if dt <= 0.0:
            return
        c, s = np.cos(self.x[2]), np.sin(self.x[2])
        rot = np.array([[c, -s], [s, c]])
        a_body = np.asarray(accel, float) - self.x[5:7]
        self.yaw_rate = float(gyro) - self.x[7]

        F = np.eye(self.N)
        F[0, 3] = F[1, 4] = dt
        F[2, 7] = -dt
        F[3, 2] = dt * (-a_body[0] * s - a_body[1] * c)
        F[4, 2] = dt * (a_body[0] * c - a_body[1] * s)
        F[3:5, 5:7] = -dt * rot

        self.x[0:2] += dt * self.x[3:5]
        self.x[3:5] += dt * rot @ a_body
        self.x[2] = wrap(self.x[2] + dt * self.yaw_rate)
        self.P = F @ self.P @ F.T + self._process_noise(dt)
        self.P = 0.5 * (self.P + self.P.T)

    def _process_noise(self, dt):
        n = self.noise
        Q = np.zeros((self.N, self.N))
        for i in (0, 1):          # white acceleration couples position and velocity
            Q[i, i] = dt**3 / 3.0 * n.q_accel
            Q[i, i + 3] = Q[i + 3, i] = dt**2 / 2.0 * n.q_accel
            Q[i + 3, i + 3] = dt * n.q_accel
        Q[2, 2] = dt * n.q_gyro
        Q[5, 5] = Q[6, 6] = dt * n.q_accel_bias
        Q[7, 7] = dt * n.q_gyro_bias
        return Q

    # -- measurements -------------------------------------------------------
    def update_position(self, position, sigma):
        """GNSS position in the local frame, with its reported accuracy."""
        H = np.zeros((2, self.N))
        H[0, 0] = H[1, 1] = 1.0
        self._update(np.asarray(position, float) - self.x[0:2], H, sigma)

    def update_velocity(self, velocity, sigma=None):
        """GNSS velocity in the local frame."""
        H = np.zeros((2, self.N))
        H[0, 3] = H[1, 4] = 1.0
        self._update(np.asarray(velocity, float) - self.x[3:5], H, sigma or self.noise.velocity)

    def update_heading(self, heading, sigma=None):
        """Heading from the magnetometer or from the GNSS course over ground."""
        H = np.zeros((1, self.N))
        H[0, 2] = 1.0
        self._update(np.array([wrap(heading - self.x[2])]), H, sigma or self.noise.heading)

    # -- motion constraints -------------------------------------------------
    def constrain_lateral_motion(self):
        """Non-holonomic constraint: wheels do not slide sideways."""
        c, s = np.cos(self.x[2]), np.sin(self.x[2])
        vx, vy = self.x[3:5]
        H = np.zeros((1, self.N))
        H[0, 2] = -c * vx - s * vy
        H[0, 3], H[0, 4] = -s, c
        self._update(np.array([s * vx - c * vy]), H, self.noise.lateral_slip)

    def constrain_zero_velocity(self):
        """ZUPT: the robot is not translating."""
        H = np.zeros((2, self.N))
        H[0, 3] = H[1, 4] = 1.0
        self._update(-self.x[3:5], H, self.noise.zero_velocity)

    def constrain_zero_rate(self, gyro):
        """ZARU: at rest the gyro reads its own bias."""
        H = np.zeros((1, self.N))
        H[0, 7] = 1.0
        self._update(np.array([float(gyro) - self.x[7]]), H, self.noise.zero_rate)

    def _update(self, innovation, H, sigma):
        R = sigma**2 * np.eye(len(innovation))
        S = H @ self.P @ H.T + R
        K = np.linalg.solve(S, H @ self.P).T
        self.x = self.x + K @ innovation
        self.x[2] = wrap(self.x[2])
        A = np.eye(self.N) - K @ H
        self.P = A @ self.P @ A.T + K @ R @ K.T     # Joseph form
        self.P = 0.5 * (self.P + self.P.T)

    # -- convenience --------------------------------------------------------
    @property
    def speed(self):
        return float(np.hypot(self.x[3], self.x[4]))
