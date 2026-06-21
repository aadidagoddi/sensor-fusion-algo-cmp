"""Convergence tests: each filter should track the simulated ground truth.

These also act as a sanity check on the sign conventions (a wrong-signed
correction would diverge instead of converge).
"""

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from sensorfusion import quaternion as quat  # noqa: E402
from sensorfusion.filters import FILTERS  # noqa: E402
from sensorfusion.sources import SimulatedSource  # noqa: E402


def _run(filter_cls, **kw):
    """Run a filter over the default sim and return per-sample roll/pitch error."""
    src = SimulatedSource(duration=20.0, rate=100.0, gyro_noise=0.005, accel_noise=0.01)
    filt = filter_cls(**kw)
    samples = list(src)
    truth = src.ground_truth
    roll_pitch_err = []
    for s, qt in zip(samples, truth):
        q = filt.update(s)
        e_true = quat.to_euler(qt)
        e_est = quat.to_euler(q)
        # Compare roll & pitch only (yaw is unobservable for a 6-axis filter).
        roll_pitch_err.append(np.degrees(np.abs(e_est[:2] - e_true[:2])))
    return np.array(roll_pitch_err)


def test_filters_converge():
    # After the initial transient, mean roll/pitch error should be small.
    for key, cls in FILTERS.items():
        err = _run(cls)
        settled = err[300:]  # discard first 3 s of convergence
        mean_err = settled.mean()
        assert mean_err < 4.0, f"{key}: mean roll/pitch error {mean_err:.2f} deg too high"


def test_quaternion_roundtrip():
    rng = np.random.default_rng(1)
    for _ in range(100):
        e = rng.uniform(-1.0, 1.0, 3)
        e[1] *= 1.4  # pitch within +/- ~80 deg to avoid gimbal lock
        q = quat.from_euler(*e)
        e2 = quat.to_euler(q)
        assert np.allclose(e, e2, atol=1e-9)


if __name__ == "__main__":
    for key, cls in FILTERS.items():
        err = _run(cls)
        settled = err[300:]
        print(
            f"{cls.name:14s} settled mean |roll,pitch| err = "
            f"{settled.mean():.3f} deg  (max {settled.max():.3f})"
        )
