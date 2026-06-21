r"""Extended Kalman Filter (quaternion state, 6-axis).

State
-----
``x = q = [w, x, y, z]`` — the body-to-world orientation quaternion, kept unit
length by re-normalizing after each update. The covariance ``P`` is 4x4.

Prediction (gyro as control input)
----------------------------------
Over one step the quaternion is propagated by the integration delta
``dq = exp(0.5 [0, omega] dt)``::

    q_pred = q (X) dq

Right-multiplication by ``dq`` is linear in ``q``, so the state-transition
Jacobian is the 4x4 matrix ``F = Omega_R(dq)`` with ``q_pred = F @ q``. The
covariance propagates as ``P_pred = F P F^T + Q``.

Measurement update (accelerometer = gravity direction)
------------------------------------------------------
The normalized accelerometer measures world-up in the body frame::

    h(q) = R(q)^T @ [0,0,1] = [2(xz - wy), 2(yz + wx), 1 - 2x^2 - 2y^2]

with measurement Jacobian ``H = dh/dq`` (3x4, identical to the Madgwick
Jacobian). The standard EKF correction then applies::

    y = z - h(q_pred)
    S = H P_pred H^T + R
    K = P_pred H^T S^{-1}
    q = normalize(q_pred + K y)
    P = (I - K H) P_pred

Because gravity carries no yaw information, the yaw direction of ``P`` is never
corrected and its variance grows — the filter "knows" yaw is uncertain.
"""

from __future__ import annotations

import numpy as np

from .. import quaternion as quat
from ..types import IMUSample
from .base import AttitudeFilter


def _right_mult_matrix(p: np.ndarray) -> np.ndarray:
    """Matrix M such that ``M @ q == quat.multiply(q, p)`` (right product)."""
    pw, px, py, pz = p
    return np.array(
        [
            [pw, -px, -py, -pz],
            [px, pw, pz, -py],
            [py, -pz, pw, px],
            [pz, py, -px, pw],
        ]
    )


def _measurement_jacobian(q: np.ndarray) -> np.ndarray:
    """H = d h(q) / d q, the 3x4 Jacobian of the predicted gravity direction."""
    w, x, y, z = q
    return np.array(
        [
            [-2.0 * y, 2.0 * z, -2.0 * w, 2.0 * x],
            [2.0 * x, 2.0 * w, 2.0 * z, 2.0 * y],
            [0.0, -4.0 * x, -4.0 * y, 0.0],
        ]
    )


class EKFFilter(AttitudeFilter):
    """Quaternion Extended Kalman Filter, 6-axis.

    Parameters
    ----------
    process_var
        Process-noise variance applied to the quaternion state per step (Q = q*I).
    accel_var
        Accelerometer measurement-noise variance (R = r*I) on the normalized
        gravity direction.
    """

    name = "EKF"

    def __init__(
        self,
        *,
        process_var: float = 1e-6,
        accel_var: float = 1e-2,
        default_dt: float = 1.0 / 100.0,
    ) -> None:
        super().__init__(default_dt=default_dt)
        self.process_var = float(process_var)
        self.accel_var = float(accel_var)
        self.P = np.eye(4) * 1e-3

    def reset(self) -> None:
        super().reset()
        self.P = np.eye(4) * 1e-3

    def _step(self, sample: IMUSample, dt: float) -> np.ndarray:
        I4 = np.eye(4)

        # --- Predict -------------------------------------------------------
        theta = sample.gyro * dt
        angle = float(np.linalg.norm(theta))
        if angle < 1e-9:
            dq = np.array([1.0, 0.5 * theta[0], 0.5 * theta[1], 0.5 * theta[2]])
        else:
            dq = quat.from_axis_angle(theta, angle)

        F = _right_mult_matrix(dq)
        q_pred = quat.normalize(F @ self.q)
        P_pred = F @ self.P @ F.T + self.process_var * I4

        # --- Update (accelerometer) ---------------------------------------
        a_norm = float(np.linalg.norm(sample.accel))
        if a_norm < 1e-6:
            self.P = P_pred
            return q_pred
        z = sample.accel / a_norm

        w, x, y, z_ = q_pred
        h = np.array(
            [
                2.0 * (x * z_ - w * y),
                2.0 * (y * z_ + w * x),
                1.0 - 2.0 * (x * x + y * y),
            ]
        )
        H = _measurement_jacobian(q_pred)

        innovation = z - h
        S = H @ P_pred @ H.T + self.accel_var * np.eye(3)
        K = P_pred @ H.T @ np.linalg.inv(S)

        q_upd = quat.normalize(q_pred + K @ innovation)
        self.P = (I4 - K @ H) @ P_pred
        return q_upd
