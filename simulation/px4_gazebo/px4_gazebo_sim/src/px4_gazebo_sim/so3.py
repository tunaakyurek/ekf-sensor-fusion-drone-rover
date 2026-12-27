"""Rotation helpers. Quaternions are [w, x, y, z] and rotate body to world."""

import numpy as np


def skew(v):
    """Matrix [v]x with skew(v) @ u == cross(v, u)."""
    x, y, z = v
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def multiply(a, b):
    """Hamilton product a * b."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw])


def conjugate(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


def exp(v):
    """Rotation vector to unit quaternion."""
    v = np.asarray(v, float)
    angle = np.linalg.norm(v)
    scale = 0.5 if angle < 1e-9 else np.sin(0.5 * angle) / angle
    return np.concatenate([[np.cos(0.5 * angle)], scale * v])


def log(q):
    """Unit quaternion to the shortest rotation vector."""
    q = np.asarray(q, float)
    if q[0] < 0:
        q = -q
    norm = np.linalg.norm(q[1:])
    return 2.0 * q[1:] if norm < 1e-9 else 2.0 * np.arctan2(norm, q[0]) * q[1:] / norm


def matrix(q):
    """Rotation matrix, body to world."""
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def from_euler(roll, pitch, yaw):
    """Quaternion from roll, pitch and yaw in ZYX order."""
    qx, qy, qz = exp([roll, 0, 0]), exp([0, pitch, 0]), exp([0, 0, yaw])
    return multiply(multiply(qz, qy), qx)


def to_euler(q):
    """Roll, pitch and yaw in ZYX order (rad)."""
    w, x, y, z = q
    return np.array([
        np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
        np.arcsin(np.clip(2 * (w * y - z * x), -1.0, 1.0)),
        np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))])
