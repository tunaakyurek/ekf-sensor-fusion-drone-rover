"""Unit tests for the rover and aerial filters."""

import numpy as np
import pytest

from rover_fusion.aerial_ekf import GRAVITY, AerialEKF
from rover_fusion.angles import rotation_matrix, wrap
from rover_fusion.rover_ekf import RoverEKF

DT = 0.02


def test_wrap_keeps_angles_in_range():
    angles = np.array([-7.0, -np.pi, 0.0, 3.2, 10.0])
    assert np.all(wrap(angles) >= -np.pi) and np.all(wrap(angles) < np.pi)
    assert np.allclose(np.cos(wrap(angles)), np.cos(angles))


def test_rover_jacobian_matches_finite_differences():
    x0 = np.array([1.0, -2.0, 0.7, 0.4, -0.3, 0.05, -0.02, 0.01])
    accel, gyro = np.array([0.6, -0.4]), 0.5

    def step(x, P):
        ekf = RoverEKF()
        ekf.x, ekf.P = x.copy(), P.copy()
        ekf.predict(DT, accel, gyro)
        return ekf

    eps = 1e-6
    numeric = np.column_stack([
        (step(x0 + eps * e, np.eye(8)).x - step(x0 - eps * e, np.eye(8)).x) / (2 * eps) for e in np.eye(8)])
    noise = step(x0, np.zeros((8, 8))).P
    propagated = step(x0, np.eye(8)).P - noise
    assert np.allclose(propagated, numeric @ numeric.T, atol=1e-6)


def test_rover_integrates_constant_acceleration():
    ekf = RoverEKF()
    for _ in range(100):
        ekf.predict(DT, [1.0, 0.0], 0.0)
    assert ekf.x[3] == pytest.approx(2.0, abs=1e-9)
    assert ekf.x[0] == pytest.approx(2.0, abs=0.05)


def test_zero_rate_update_learns_gyro_bias():
    ekf, bias = RoverEKF(), 0.004
    for _ in range(500):
        ekf.predict(DT, [0.0, 0.0], bias)
        ekf.constrain_zero_velocity()
        ekf.constrain_zero_rate(bias)
    assert ekf.x[7] == pytest.approx(bias, abs=2e-4)


def test_lateral_constraint_removes_sideways_velocity():
    ekf = RoverEKF()
    ekf.x[2] = 0.5
    ekf.x[3:5] = [0.5 * np.cos(0.5) - 0.2 * np.sin(0.5), 0.5 * np.sin(0.5) + 0.2 * np.cos(0.5)]
    ekf.P = np.diag([1, 1, 1e-6, 1, 1, 1e-6, 1e-6, 1e-6]).astype(float)
    ekf.constrain_lateral_motion()
    c, s = np.cos(ekf.x[2]), np.sin(ekf.x[2])
    assert abs(-s * ekf.x[3] + c * ekf.x[4]) < 0.01
    assert c * ekf.x[3] + s * ekf.x[4] == pytest.approx(0.5, abs=0.01)


def test_heading_update_crosses_the_wrap():
    ekf = RoverEKF()
    ekf.x[2], ekf.P[2, 2] = np.radians(179.0), 1.0
    ekf.update_heading(np.radians(-179.0), sigma=0.01)
    assert abs(np.degrees(wrap(ekf.x[2] - np.radians(-179.0)))) < 0.1


def test_covariance_stays_symmetric_and_positive():
    rng, ekf = np.random.default_rng(0), RoverEKF()
    for k in range(2000):
        ekf.predict(DT, rng.normal(0, 0.5, 2), rng.normal(0, 0.5))
        if k % 10 == 0:
            ekf.update_position(rng.normal(0, 2.0, 2), sigma=2.0)
            ekf.constrain_lateral_motion()
    assert np.allclose(ekf.P, ekf.P.T)
    assert np.linalg.eigvalsh(ekf.P).min() > 0


def test_aerial_filter_holds_hover():
    ekf = AerialEKF()
    truth_f = rotation_matrix(0, 0, 0.3).T @ -GRAVITY
    ekf.x[8] = 0.3
    for k in range(500):
        ekf.predict(DT, truth_f, [0.0, 0.0, 0.0])
        if k % 5 == 0:
            ekf.update_position([0.0, 0.0, 0.0], sigma=1.0)
            ekf.update_altitude(0.0)
            ekf.update_heading(0.3)
    assert np.allclose(ekf.x[:6], 0.0, atol=1e-6)
    assert ekf.x[8] == pytest.approx(0.3, abs=1e-6)


def test_aerial_filter_corrects_tilt_error_from_position():
    ekf = AerialEKF()
    ekf.x[7] = np.radians(2.0)          # wrong initial pitch
    for k in range(3000):
        ekf.predict(DT, -GRAVITY, [0.0, 0.0, 0.0])
        if k % 5 == 0:
            ekf.update_position([0.0, 0.0, 0.0], sigma=1.0)
    assert abs(np.degrees(ekf.x[7])) < 0.2
