"""Data-source abstraction.

A source is any iterable of :class:`~sensorfusion.types.IMUSample`. Offline
sources (simulated, CSV replay) yield as fast as the consumer pulls unless
``realtime=True`` paces them to wall-clock time; the live BLE source is inherently
real-time. Sources that know the true orientation (the simulator) also expose a
parallel ``ground_truth`` list of quaternions for accuracy evaluation.
"""

from __future__ import annotations

import time
from collections.abc import Iterator

import numpy as np

from ..types import IMUSample


class Source:
    """Base class: subclasses implement :meth:`_generate`."""

    #: If the subclass produces ground-truth quaternions, it appends them here
    #: in lock-step with the yielded samples (else stays empty).
    def __init__(self, *, realtime: bool = False) -> None:
        self.realtime = realtime
        self.ground_truth: list[np.ndarray] = []

    def _generate(self) -> Iterator[IMUSample]:
        raise NotImplementedError

    def __iter__(self) -> Iterator[IMUSample]:
        t0_wall = time.perf_counter()
        t0_sample: float | None = None
        for sample in self._generate():
            if self.realtime:
                if t0_sample is None:
                    t0_sample = sample.t
                target = t0_wall + (sample.t - t0_sample)
                delay = target - time.perf_counter()
                if delay > 0:
                    time.sleep(delay)
            yield sample
