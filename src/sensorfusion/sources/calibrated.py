"""Source wrapper that estimates and removes gyro bias.

Wrap any source; on the first iteration it consumes a short *still* warmup window
to estimate the gyro bias, then yields every sample (including the buffered
warmup ones) with that bias subtracted from the gyro. Because the correction is
applied at the source, all three filters downstream benefit identically.

If the warmup window doesn't look stationary, the bias is **not** applied (a
moving board would otherwise calibrate garbage) and a warning is issued.
"""

from __future__ import annotations

from collections.abc import Callable, Iterator

import numpy as np

from ..calibration import BiasEstimate, estimate_gyro_bias
from ..types import IMUSample
from .base import Source


class CalibratedSource(Source):
    """Estimate gyro bias from a warmup window and subtract it from all samples.

    Parameters
    ----------
    inner
        The wrapped source (sim, replay, or BLE).
    warmup_s
        Length of the stationary window used to estimate the bias.
    require_still
        If True (default), refuse to apply a bias estimated from a window that
        didn't look stationary.
    on_bias
        Optional callback invoked once with the :class:`BiasEstimate`.
    """

    def __init__(
        self,
        inner: Source,
        *,
        warmup_s: float = 1.0,
        require_still: bool = True,
        on_bias: Callable[[BiasEstimate], None] | None = None,
    ) -> None:
        super().__init__(realtime=False)  # inner already paces if needed
        self.inner = inner
        self.warmup_s = float(warmup_s)
        self.require_still = require_still
        self.on_bias = on_bias
        self.bias = np.zeros(3)
        # Expose the inner source's ground truth (same list object) for evaluation.
        self.ground_truth = inner.ground_truth

    def _generate(self) -> Iterator[IMUSample]:
        it = iter(self.inner)

        # 1. Buffer a warmup window (by elapsed sample time).
        warmup: list[IMUSample] = []
        for s in it:
            warmup.append(s)
            if len(warmup) >= 10 and (s.t - warmup[0].t) >= self.warmup_s:
                break

        # 2. Estimate the bias and decide whether to trust it.
        est = estimate_gyro_bias(warmup)
        if est.is_stationary or not self.require_still:
            self.bias = est.bias
        else:
            self.bias = np.zeros(3)
        if self.on_bias is not None:
            self.on_bias(est)

        # 3. Yield the buffered window, then the rest, all bias-corrected.
        for s in warmup:
            yield self._apply(s)
        for s in it:
            yield self._apply(s)

    def _apply(self, s: IMUSample) -> IMUSample:
        return IMUSample(t=s.t, accel=s.accel, gyro=s.gyro - self.bias)
