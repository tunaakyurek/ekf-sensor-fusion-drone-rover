"""Angle and rotation helpers shared by the filters."""

import numpy as np


def wrap(angle):
    """Wrap radians to [-pi, pi)."""
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


def rotation_matrix(roll, pitch, yaw):
    """Body-to-NED rotation for ZYX (yaw-pitch-roll) Euler angles."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def euler_rate_matrix(roll, pitch):
    """Map body rates [p, q, r] to ZYX Euler-angle rates."""
    cp = np.cos(pitch)
    if abs(cp) < 1e-6:
        cp = np.copysign(1e-6, cp)
    tp = np.sin(pitch) / cp
    return np.array([
        [1.0, np.sin(roll) * tp, np.cos(roll) * tp],
        [0.0, np.cos(roll), -np.sin(roll)],
        [0.0, np.sin(roll) / cp, np.cos(roll) / cp],
    ])
