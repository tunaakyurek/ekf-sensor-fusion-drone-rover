"""Checks of the error-state filter that need no ROS installation."""

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "px4_gazebo_sim" / "src"))

from px4_gazebo_sim import so3                                                   # noqa: E402
from px4_gazebo_sim.error_state_filter import GRAVITY, ErrorStateFilter, FilterNoise   # noqa: E402
from px4_gazebo_sim.geodesy import LocalFrame                                    # noqa: E402

LEVEL = np.array([1.0, 0.0, 0.0, 0.0])


def test_exp_and_log_are_inverse():
    rng = np.random.default_rng(1)
    for v in rng.uniform(-1.5, 1.5, size=(50, 3)):          # shorter than pi
        assert np.allclose(so3.log(so3.exp(v)), v)
    assert np.allclose(so3.log(-so3.exp([0.1, 0.2, 0.3])), [0.1, 0.2, 0.3])


def test_quaternion_and_matrix_products_agree():
    a, b = so3.exp([0.3, -0.5, 0.8]), so3.exp([-1.0, 0.2, 0.4])
    assert np.allclose(so3.matrix(so3.multiply(a, b)), so3.matrix(a) @ so3.matrix(b))
    assert np.allclose(so3.to_euler(so3.from_euler(0.2, -0.3, 1.1)), [0.2, -0.3, 1.1])


def test_prediction_jacobian_matches_finite_differences():
    """Propagate small errors through the model and compare with the covariance step."""
    accel, gyro, dt, eps = np.array([1.5, -0.8, 9.0]), np.array([0.4, -0.3, 0.7]), 0.02, 1e-6
    q0 = so3.exp([0.2, -0.4, 1.3])                    # far from level and from north
    silent = FilterNoise(accel=0, gyro=0, accel_bias=0, gyro_bias=0)

    def propagate(error):
        f = ErrorStateFilter(error[0:3], error[3:6], so3.multiply(q0, so3.exp(error[6:9])), silent)
        f.b_a, f.b_g = error[9:12].copy(), error[12:15].copy()
        f.predict(accel, gyro, dt)
        return f

    base = propagate(np.zeros(15))
    F = np.zeros((15, 15))
    for i in range(15):
        moved = propagate(eps * np.eye(15)[i])
        F[:, i] = np.concatenate([
            moved.p - base.p, moved.v - base.v,
            so3.log(so3.multiply(so3.conjugate(base.q), moved.q)),
            moved.b_a - base.b_a, moved.b_g - base.b_g]) / eps
    P0 = np.diag(np.repeat(np.square(silent.initial), 3))
    assert np.allclose(base.P, F @ P0 @ F.T, atol=2e-4)


def test_hover_with_biased_imu_converges():
    rng = np.random.default_rng(2)
    f = ErrorStateFilter([0.3, -0.3, 0.2], np.zeros(3), so3.exp([0.03, -0.03, 0.0]),
                         FilterNoise(accel=0.1, gyro=0.002, gnss_delay=0.0))
    bias = np.array([0.05, -0.05, 0.1])
    for k in range(1, 6001):
        f.predict(-GRAVITY + bias + rng.normal(0, 0.05, 3), rng.normal(0, 0.001, 3), 0.02)
        if k % 10 == 0:
            f.update_position(rng.normal(0, 0.05, 3))
    assert np.linalg.norm(f.p) < 0.1
    assert abs(f.b_a[2] - bias[2]) < 0.03
    assert np.all(np.linalg.eigvalsh(f.P) > 0)


def test_gnss_delay_is_compensated():
    """At constant speed, late fixes must not leave a lag behind."""
    speed, delay = np.array([5.0, 0.0, 0.0]), 0.08
    f = ErrorStateFilter(np.zeros(3), speed, LEVEL, FilterNoise(gnss_delay=delay))
    for k in range(1, 1001):
        f.predict(-GRAVITY, np.zeros(3), 0.02)
        if k % 20 == 0:
            f.update_position(speed * (0.02 * k - delay))
    assert np.linalg.norm(f.p - speed * 20.0) < 1e-6


def test_outliers_are_rejected_but_never_forever():
    f = ErrorStateFilter(np.zeros(3), np.zeros(3), LEVEL, reject_outliers=True)
    answers = [f.update_position([100.0, 0.0, 0.0])[1] for _ in range(f.MAX_REJECTIONS + 1)]
    assert answers == [False] * f.MAX_REJECTIONS + [True]


def test_local_frame_distances():
    frame = LocalFrame(60.0, 25.0, 0.0)
    east, north, up = frame.to_enu(60.001, 25.001, 3.0)
    assert np.isclose(north, 111.42, atol=0.05)      # one thousandth of a degree at 60 N
    assert np.isclose(east, 55.80, atol=0.05)
    assert up == 3.0
