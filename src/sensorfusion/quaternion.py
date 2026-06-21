"""Minimal, dependency-light quaternion algebra.

Quaternions are stored as ``np.ndarray`` of shape ``(4,)`` in scalar-first
order ``[w, x, y, z]`` and (where it matters) assumed unit length. The
convention is *body-to-world*: see :mod:`sensorfusion.types`.

These routines are written for clarity and to mirror the C implementation in
``c/quaternion.c`` one-to-one, not for numpy vectorization across batches.
"""

from __future__ import annotations

import numpy as np

IDENTITY = np.array([1.0, 0.0, 0.0, 0.0])


def multiply(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Hamilton product ``a ⊗ b`` (apply b first, then a)."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array(
        [
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        ]
    )


def conjugate(q: np.ndarray) -> np.ndarray:
    """Conjugate (== inverse for unit quaternions)."""
    return np.array([q[0], -q[1], -q[2], -q[3]])


def normalize(q: np.ndarray) -> np.ndarray:
    """Return ``q`` scaled to unit length (identity if it is ~zero)."""
    n = float(np.linalg.norm(q))
    if n < 1e-12:
        return IDENTITY.copy()
    return q / n


def rotate_vector(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Rotate body-frame vector ``v`` into the world frame: ``q ⊗ v ⊗ q*``."""
    qv = np.array([0.0, v[0], v[1], v[2]])
    return multiply(multiply(q, qv), conjugate(q))[1:]


def to_rotation_matrix(q: np.ndarray) -> np.ndarray:
    """Body-to-world rotation matrix R(q) (3x3)."""
    w, x, y, z = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def from_axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
    """Unit quaternion for a rotation of ``angle`` rad about ``axis``."""
    axis = np.asarray(axis, dtype=float)
    n = float(np.linalg.norm(axis))
    if n < 1e-12:
        return IDENTITY.copy()
    half = 0.5 * angle
    s = np.sin(half) / n
    return np.array([np.cos(half), axis[0] * s, axis[1] * s, axis[2] * s])


def derivative(q: np.ndarray, omega: np.ndarray) -> np.ndarray:
    """Quaternion time-derivative for body angular velocity ``omega`` (rad/s).

    ``q_dot = 0.5 * q ⊗ [0, omega]``  (kinematic equation of rotation).
    """
    return 0.5 * multiply(q, np.array([0.0, omega[0], omega[1], omega[2]]))


def integrate(q: np.ndarray, omega: np.ndarray, dt: float) -> np.ndarray:
    """Propagate ``q`` by angular velocity ``omega`` over ``dt`` (re-normalized).

    Uses the closed-form exponential map of the rotation vector ``omega*dt``,
    which is exact for constant ``omega`` and avoids first-order drift.
    """
    theta = omega * dt
    angle = float(np.linalg.norm(theta))
    if angle < 1e-9:
        # First-order fallback avoids a 0/0 in the axis at tiny rotations.
        dq = np.array([1.0, 0.5 * theta[0], 0.5 * theta[1], 0.5 * theta[2]])
    else:
        dq = from_axis_angle(theta, angle)
    return normalize(multiply(q, dq))


def to_euler(q: np.ndarray) -> np.ndarray:
    """Return [roll, pitch, yaw] in radians (aerospace ZYX, intrinsic).

    roll about body X, pitch about body Y, yaw about body Z. Pitch is clamped
    to +/- 90 deg with gimbal-lock handling at the singularity.
    """
    w, x, y, z = q
    # roll (x-axis rotation)
    sinr_cosp = 2 * (w * x + y * z)
    cosr_cosp = 1 - 2 * (x * x + y * y)
    roll = np.arctan2(sinr_cosp, cosr_cosp)
    # pitch (y-axis rotation), clamp for numerical safety
    sinp = 2 * (w * y - z * x)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = np.arcsin(sinp)
    # yaw (z-axis rotation)
    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y * y + z * z)
    yaw = np.arctan2(siny_cosp, cosy_cosp)
    return np.array([roll, pitch, yaw])


def from_euler(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Build a quaternion from aerospace ZYX Euler angles (radians)."""
    cr, sr = np.cos(roll / 2), np.sin(roll / 2)
    cp, sp = np.cos(pitch / 2), np.sin(pitch / 2)
    cy, sy = np.cos(yaw / 2), np.sin(yaw / 2)
    return np.array(
        [
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        ]
    )


def angular_distance(a: np.ndarray, b: np.ndarray) -> float:
    """Smallest rotation angle (rad) between two unit quaternions."""
    d = abs(float(np.dot(normalize(a), normalize(b))))
    d = min(1.0, d)
    return 2.0 * np.arccos(d)
