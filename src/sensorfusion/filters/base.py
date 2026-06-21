"""Common interface for the attitude filters.

Every filter consumes :class:`~sensorfusion.types.IMUSample` objects and
maintains a unit orientation quaternion (body-to-world, scalar-first). The base
class owns the timekeeping: it derives ``dt`` from successive sample timestamps
so the concrete filters only implement the math of a single step.
"""

from __future__ import annotations

import numpy as np

from .. import quaternion as quat
from ..types import IMUSample


class AttitudeFilter:
    """Abstract base for a 6-axis (accel + gyro) attitude estimator."""

    #: Human-readable name, overridden by subclasses.
    name: str = "base"

    def __init__(self, *, default_dt: float = 1.0 / 100.0) -> None:
        #: Current orientation estimate, body-to-world unit quaternion.
        self.q: np.ndarray = quat.IDENTITY.copy()
        #: Fallback dt used for the very first sample (no previous timestamp).
        self.default_dt = float(default_dt)
        self._last_t: float | None = None

    def reset(self) -> None:
        """Reset orientation to identity and forget timing state."""
        self.q = quat.IDENTITY.copy()
        self._last_t = None

    def _dt_for(self, sample: IMUSample) -> float:
        """Compute a sane, positive dt from the sample's timestamp."""
        if self._last_t is None:
            dt = self.default_dt
        else:
            dt = sample.t - self._last_t
            # Guard against duplicate timestamps, clock resets, and stalls.
            if not np.isfinite(dt) or dt <= 0.0 or dt > 1.0:
                dt = self.default_dt
        self._last_t = sample.t
        return dt

    def update(self, sample: IMUSample) -> np.ndarray:
        """Advance the estimate with one sample and return the new quaternion."""
        dt = self._dt_for(sample)
        self.q = quat.normalize(self._step(sample, dt))
        return self.q

    def _step(self, sample: IMUSample, dt: float) -> np.ndarray:
        """Return the (not-yet-normalized) updated quaternion. Override me."""
        raise NotImplementedError

    @property
    def euler(self) -> np.ndarray:
        """Current orientation as [roll, pitch, yaw] in radians."""
        return quat.to_euler(self.q)

    @property
    def euler_deg(self) -> np.ndarray:
        """Current orientation as [roll, pitch, yaw] in degrees."""
        return np.degrees(quat.to_euler(self.q))
