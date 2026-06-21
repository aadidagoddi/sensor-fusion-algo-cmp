"""Shared data types and unit/frame conventions used across the whole project.

Conventions (every filter, source, and the firmware agree on these)
-------------------------------------------------------------------
Units
    accelerometer : g            (1 g = 9.80665 m/s^2). At rest the magnitude
                                  is ~1.0. Only the *direction* is used by the
                                  filters, so the absolute scale cancels.
    gyroscope     : rad/s        (firmware sends deg/s; the BLE parser converts).
    time          : seconds (float), monotonic.

Body frame (sensor)
    Right-handed, fixed to the board. Axes follow the LSM6DS3 silkscreen on the
    XIAO nRF52840 Sense: +X, +Y in the board plane, +Z out of the top face.

World frame (reference)
    Right-handed, Z up. Gravity points along world -Z, so a *stationary*
    accelerometer measures the reaction (specific force) along world +Z, i.e.
    the normalized gravity reference is ``GRAVITY_REF = [0, 0, 1]``.

Orientation quaternion
    ``q = [w, x, y, z]`` (scalar first), unit length, Hamilton product.
    It is the *body-to-world* attitude: ``v_world = q * v_body * conj(q)``.
    Equivalently its rotation matrix R(q) maps body vectors into the world
    frame, and ``R(q).T @ GRAVITY_REF`` is the gravity direction expressed in
    the body frame (what the accelerometer should read at rest).
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

#: 1 g in m/s^2.
G_TO_MS2: float = 9.80665

#: Normalized gravity reference direction in the world frame (Z up).
GRAVITY_REF: np.ndarray = np.array([0.0, 0.0, 1.0])


@dataclass(slots=True)
class IMUSample:
    """A single time-stamped inertial measurement.

    Attributes
    ----------
    t : float
        Timestamp in seconds (monotonic). Successive samples need not be
        evenly spaced; filters use the actual dt between samples.
    accel : np.ndarray, shape (3,)
        Accelerometer reading in g, body frame [ax, ay, az].
    gyro : np.ndarray, shape (3,)
        Gyroscope reading in rad/s, body frame [gx, gy, gz].
    """

    t: float
    accel: np.ndarray = field(default_factory=lambda: np.zeros(3))
    gyro: np.ndarray = field(default_factory=lambda: np.zeros(3))

    def __post_init__(self) -> None:
        # Coerce to contiguous float64 vectors so downstream math is uniform.
        self.accel = np.ascontiguousarray(self.accel, dtype=np.float64).reshape(3)
        self.gyro = np.ascontiguousarray(self.gyro, dtype=np.float64).reshape(3)
