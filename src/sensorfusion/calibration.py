"""Gyro-bias estimation.

A stationary MEMS gyro reads a small constant offset (bias) instead of zero. On
a 6-axis system that bias integrates straight into unbounded **yaw drift** (and a
roll/pitch lag), so subtracting it is the highest-leverage fix available without
adding a magnetometer.

The estimate is just the mean gyro over a short *still* window. The catch is the
window must actually be still: averaging while the board moves would bake real
rotation into the "bias." :func:`estimate_gyro_bias` therefore also reports
whether the window looked stationary (low gyro spread, accel magnitude ≈ 1 g) so
callers can refuse a bad calibration.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .types import IMUSample

# Stationarity thresholds. Note bias shows up as a constant *offset*, which barely
# affects the standard deviation — so a high gyro spread means genuine motion, not
# a large bias. That is exactly what we want to reject.
_GYRO_STD_LIMIT = 0.05      # rad/s (~2.9 deg/s) per-axis spread allowed
_ACCEL_MAG_TOL = 0.15       # g, allowed |‖accel‖ - 1|


@dataclass
class BiasEstimate:
    bias: np.ndarray             # rad/s, length 3
    is_stationary: bool          # did the window look still enough to trust?
    n: int                       # samples used
    gyro_std: np.ndarray         # per-axis gyro std over the window (rad/s)
    accel_mag: float             # mean accelerometer magnitude (g)

    @property
    def bias_dps(self) -> np.ndarray:
        return np.degrees(self.bias)


def estimate_gyro_bias(samples: list[IMUSample]) -> BiasEstimate:
    """Estimate gyro bias (rad/s) from a window of presumed-stationary samples."""
    if not samples:
        return BiasEstimate(np.zeros(3), False, 0, np.zeros(3), 0.0)

    gyro = np.array([s.gyro for s in samples])
    accel = np.array([s.accel for s in samples])
    bias = gyro.mean(axis=0)
    gyro_std = gyro.std(axis=0)
    accel_mag = float(np.linalg.norm(accel, axis=1).mean())

    stationary = bool(
        np.all(gyro_std < _GYRO_STD_LIMIT)
        and abs(accel_mag - 1.0) < _ACCEL_MAG_TOL
    )
    return BiasEstimate(bias, stationary, len(samples), gyro_std, accel_mag)
