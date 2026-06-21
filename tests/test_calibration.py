"""Gyro-bias calibration: recover a known bias, reject a moving window."""

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from sensorfusion.calibration import estimate_gyro_bias  # noqa: E402
from sensorfusion.sources import CalibratedSource, SimulatedSource  # noqa: E402

_STILL = lambda t: np.zeros(3)  # constant orientation -> no rotation  # noqa: E731
_TRUE_BIAS = np.array([0.05, -0.08, 0.03])


def _still_source(**kw):
    return SimulatedSource(
        duration=3.0, rate=100.0, motion=_STILL, gyro_bias=_TRUE_BIAS,
        gyro_noise=0.004, accel_noise=0.01, **kw
    )


def test_estimate_recovers_known_bias():
    samples = list(_still_source())
    est = estimate_gyro_bias(samples)
    assert est.is_stationary
    assert np.allclose(est.bias, _TRUE_BIAS, atol=0.01)


def test_moving_window_flagged_not_stationary():
    # The default sim wobbles continuously -> not still.
    samples = list(SimulatedSource(duration=2.0, rate=100.0))
    est = estimate_gyro_bias(samples)
    assert not est.is_stationary


def test_calibrated_source_removes_bias():
    cal = CalibratedSource(_still_source(), warmup_s=1.0)
    samples = list(cal)
    assert np.allclose(cal.bias, _TRUE_BIAS, atol=0.01)
    # After correction, the mean gyro should sit at ~zero.
    gyro_mean = np.array([s.gyro for s in samples]).mean(axis=0)
    assert np.all(np.abs(gyro_mean) < 0.01)


def test_not_still_bias_not_applied():
    # require_still=True: a moving warmup must NOT apply a (bogus) bias.
    cal = CalibratedSource(SimulatedSource(duration=2.0, rate=100.0), warmup_s=1.0)
    list(cal)
    assert np.allclose(cal.bias, 0.0)
