r"""Complementary filter (6-axis).

Idea
----
The gyroscope is accurate over the short term but its integral drifts. The
accelerometer is noisy short-term but, because it senses gravity, it is
drift-free for roll and pitch over the long term. A complementary filter blends
the two so that the gyro dominates at high frequency and the accelerometer
gently corrects low-frequency drift:

    q  <-  alpha * (gyro-integrated q)  (+)  (1 - alpha) * (accel-derived tilt)

Quaternion form used here
-------------------------
1. **Predict** with the gyro by integrating the kinematic equation over dt::

       q_pred = integrate(q, gyro, dt)

2. **Measure** gravity. The normalized accelerometer vector is the world "up"
   direction expressed in the body frame. The same direction predicted from
   ``q_pred`` is the third row of R(q_pred)::

       g_pred = R(q_pred)^T @ [0, 0, 1]

3. **Correct** by the small rotation that carries ``g_pred`` onto the measured
   ``a_meas``, applied with gain ``1 - alpha``. Because gravity is invariant to
   yaw, this only nudges roll and pitch — yaw is left to the gyro (and therefore
   drifts, as expected for any 6-axis filter).

The accelerometer is down-weighted when its magnitude departs from 1 g, since
that indicates linear acceleration contaminating the gravity estimate.
"""

from __future__ import annotations

import numpy as np

from .. import quaternion as quat
from ..types import IMUSample
from .base import AttitudeFilter


class ComplementaryFilter(AttitudeFilter):
    """Quaternion complementary filter.

    Parameters
    ----------
    alpha
        Gyro trust in [0, 1]. Higher = smoother but slower to correct drift.
        0.98 is typical for ~100 Hz IMU data.
    accel_reject
        Half-width of the gravity-magnitude acceptance band (in g). Samples with
        ``|‖accel‖ - 1| > accel_reject`` get no accelerometer correction.
    """

    name = "Complementary"

    def __init__(
        self,
        *,
        alpha: float = 0.98,
        accel_reject: float = 0.25,
        default_dt: float = 1.0 / 100.0,
    ) -> None:
        super().__init__(default_dt=default_dt)
        self.alpha = float(alpha)
        self.accel_reject = float(accel_reject)

    def _step(self, sample: IMUSample, dt: float) -> np.ndarray:
        # 1. Gyro prediction.
        q_pred = quat.integrate(self.q, sample.gyro, dt)

        # 2. Skip the correction if the accelerometer is unreliable this step.
        a_norm = float(np.linalg.norm(sample.accel))
        if a_norm < 1e-6 or abs(a_norm - 1.0) > self.accel_reject:
            return q_pred
        a_meas = sample.accel / a_norm

        # Predicted gravity direction in the body frame = 3rd row of R(q_pred).
        R = quat.to_rotation_matrix(q_pred)
        g_pred = R[2, :]

        # 3. Body-frame correction dq applied on the right (q' = q_pred ⊗ dq)
        #    makes the new predicted body-up = R(dq)^T g_pred. For that to equal
        #    a_meas, R(dq) must map a_meas -> g_pred, i.e. axis = a_meas × g_pred.
        axis = np.cross(a_meas, g_pred)
        s = float(np.linalg.norm(axis))
        c = float(np.clip(np.dot(g_pred, a_meas), -1.0, 1.0))
        if s < 1e-9:
            # Vectors already (anti)parallel; nothing to correct.
            return q_pred
        angle = np.arctan2(s, c)
        gain = 1.0 - self.alpha
        dq = quat.from_axis_angle(axis / s, gain * angle)

        # Apply the partial correction as a body-frame (right) rotation.
        return quat.multiply(q_pred, dq)
