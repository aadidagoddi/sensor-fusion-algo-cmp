r"""Madgwick filter (6-axis / IMU variant).

Sebastian Madgwick's filter (2010) fuses gyro and accelerometer using a single
gradient-descent correction step, which makes it cheap yet accurate.

Step
----
1. **Gyro rate of change** of the quaternion::

       q_dot_gyro = 0.5 * q (X) [0, gx, gy, gz]

2. **Accelerometer objective.** The normalized accelerometer ``a`` should equal
   the world-up direction rotated into the body frame, i.e. the third row of
   R(q). Define the error::

       f(q) = R(q)^T @ [0,0,1] - a
            = [ 2(xz - wy) - a_x,
                2(yz + wx) - a_y,
                (1 - 2x^2 - 2y^2) - a_z ]     with q = [w, x, y, z]

   and its 3x4 Jacobian J = df/dq. The gradient ``J^T f`` points along the
   steepest increase of the gravity error; the *normalized* gradient is the
   correction direction.

3. **Fuse.** Subtract a step of size ``beta`` along the normalized gradient from
   the gyro derivative, then integrate::

       q_dot = q_dot_gyro - beta * grad/‖grad‖
       q     = normalize(q + q_dot * dt)

``beta`` trades gyro trust against accelerometer trust (it has units of rad/s and
represents the assumed gyro error). Larger beta = faster drift correction, more
accelerometer noise bleed-through.
"""

from __future__ import annotations

import numpy as np

from .. import quaternion as quat
from ..types import IMUSample
from .base import AttitudeFilter


class MadgwickFilter(AttitudeFilter):
    """Madgwick gradient-descent filter, 6-axis variant.

    Parameters
    ----------
    beta
        Filter gain (rad/s). 0.1 is a good default for ~100 Hz hobby IMUs.
    """

    name = "Madgwick"

    def __init__(self, *, beta: float = 0.1, default_dt: float = 1.0 / 100.0) -> None:
        super().__init__(default_dt=default_dt)
        self.beta = float(beta)

    def _step(self, sample: IMUSample, dt: float) -> np.ndarray:
        q = self.q
        w, x, y, z = q
        gx, gy, gz = sample.gyro

        # Gyro-only quaternion derivative.
        q_dot = quat.derivative(q, sample.gyro)

        a_norm = float(np.linalg.norm(sample.accel))
        if a_norm > 1e-6:
            ax, ay, az = sample.accel / a_norm

            # Objective f(q): predicted body-gravity (3rd row of R) minus accel.
            f = np.array(
                [
                    2.0 * (x * z - w * y) - ax,
                    2.0 * (y * z + w * x) - ay,
                    (1.0 - 2.0 * (x * x + y * y)) - az,
                ]
            )

            # Jacobian J = df/dq  (3x4), rows = f components, cols = [w,x,y,z].
            J = np.array(
                [
                    [-2.0 * y, 2.0 * z, -2.0 * w, 2.0 * x],
                    [2.0 * x, 2.0 * w, 2.0 * z, 2.0 * y],
                    [0.0, -4.0 * x, -4.0 * y, 0.0],
                ]
            )

            grad = J.T @ f
            gn = float(np.linalg.norm(grad))
            if gn > 1e-12:
                q_dot = q_dot - self.beta * (grad / gn)

        return q + q_dot * dt
