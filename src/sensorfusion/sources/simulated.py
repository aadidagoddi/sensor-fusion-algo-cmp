"""Synthetic IMU source with known ground truth.

A smooth analytic orientation trajectory is sampled at the requested rate. The
gyro signal is derived *from the trajectory itself* (finite-difference of the
true quaternion) so that gyro and accelerometer are mutually consistent — the
filters should reconstruct the true roll/pitch. Realistic imperfections (gyro
bias, white noise, and optional linear-acceleration disturbances that violate
the gravity assumption) can be layered on to stress-test the filters.
"""

from __future__ import annotations

from collections.abc import Callable, Iterator

import numpy as np

from .. import quaternion as quat
from ..types import GRAVITY_REF, IMUSample
from .base import Source


def _default_motion(t: float) -> np.ndarray:
    """Default truth trajectory: gentle, multi-axis Euler angles (radians)."""
    roll = np.radians(35.0) * np.sin(2 * np.pi * 0.20 * t)
    pitch = np.radians(25.0) * np.sin(2 * np.pi * 0.13 * t + 1.0)
    yaw = np.radians(45.0) * np.sin(2 * np.pi * 0.07 * t)
    return np.array([roll, pitch, yaw])


class SimulatedSource(Source):
    """Generate consistent accel+gyro for a known orientation trajectory.

    Parameters
    ----------
    duration, rate
        Length (s) and sample rate (Hz).
    motion
        ``t -> [roll, pitch, yaw]`` in radians. Defaults to a gentle wobble.
    gyro_bias
        Constant gyro bias (rad/s, length-3) added to every sample.
    gyro_noise, accel_noise
        White-noise standard deviations (gyro rad/s, accel g).
    linear_accel
        Optional ``t -> [ax, ay, az]`` world-frame linear acceleration (g) that
        contaminates the accelerometer, breaking the pure-gravity assumption.
    seed
        RNG seed for reproducible noise.
    """

    def __init__(
        self,
        *,
        duration: float = 30.0,
        rate: float = 100.0,
        motion: Callable[[float], np.ndarray] = _default_motion,
        gyro_bias: np.ndarray | None = None,
        gyro_noise: float = 0.01,
        accel_noise: float = 0.02,
        linear_accel: Callable[[float], np.ndarray] | None = None,
        seed: int = 0,
        realtime: bool = False,
    ) -> None:
        super().__init__(realtime=realtime)
        self.duration = float(duration)
        self.rate = float(rate)
        self.motion = motion
        self.gyro_bias = (
            np.zeros(3) if gyro_bias is None else np.asarray(gyro_bias, float)
        )
        self.gyro_noise = float(gyro_noise)
        self.accel_noise = float(accel_noise)
        self.linear_accel = linear_accel
        self.rng = np.random.default_rng(seed)

    def _generate(self) -> Iterator[IMUSample]:
        dt = 1.0 / self.rate
        n = int(self.duration * self.rate)
        prev_q: np.ndarray | None = None

        for i in range(n):
            t = i * dt
            roll, pitch, yaw = self.motion(t)
            q_true = quat.from_euler(roll, pitch, yaw)
            self.ground_truth.append(q_true)

            # Body angular velocity from the true trajectory (finite difference).
            if prev_q is None:
                omega = np.zeros(3)
            else:
                dq = quat.multiply(quat.conjugate(prev_q), q_true)
                if dq[0] < 0:  # keep the short way round
                    dq = -dq
                omega = 2.0 * dq[1:] / dt
            prev_q = q_true

            gyro = omega + self.gyro_bias + self.rng.normal(0, self.gyro_noise, 3)

            # Accelerometer senses world-up in the body frame (= 3rd row of R),
            # plus any linear-acceleration disturbance rotated into the body.
            R = quat.to_rotation_matrix(q_true)
            accel = R.T @ GRAVITY_REF
            if self.linear_accel is not None:
                accel = accel + R.T @ self.linear_accel(t)
            accel = accel + self.rng.normal(0, self.accel_noise, 3)

            yield IMUSample(t=t, accel=accel, gyro=gyro)
