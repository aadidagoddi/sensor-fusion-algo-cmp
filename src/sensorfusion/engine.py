"""Runs several filters over one source in lock-step and records their output.

The engine consumes a source on a background thread, feeds every sample to each
filter, and keeps both the latest orientation and a rolling history per filter.
This decouples the (possibly real-time) data rate from the render rate, so the
visualizer just reads whatever is current. It also tracks per-filter wall-clock
update cost, which the live view and the benchmark both reuse.
"""

from __future__ import annotations

import threading
import time
from collections import deque

import numpy as np

from . import quaternion as quat
from .filters.base import AttitudeFilter
from .sources.base import Source


class FilterTrack:
    """Latest state + rolling history for a single filter."""

    def __init__(self, filt: AttitudeFilter, history: int) -> None:
        self.filter = filt
        self.q = quat.IDENTITY.copy()
        self.t_hist: deque[float] = deque(maxlen=history)
        self.euler_hist: deque[np.ndarray] = deque(maxlen=history)
        # Exponential moving average of per-update cost in microseconds.
        self.ema_update_us = 0.0
        self.n_updates = 0

    def push(self, t: float, q: np.ndarray, update_us: float) -> None:
        self.q = q
        self.t_hist.append(t)
        self.euler_hist.append(np.degrees(quat.to_euler(q)))
        self.n_updates += 1
        a = 0.02
        self.ema_update_us = (
            update_us if self.n_updates == 1
            else (1 - a) * self.ema_update_us + a * update_us
        )


class FusionEngine:
    """Drive a set of filters from a source on a background thread."""

    def __init__(
        self,
        source: Source,
        filters: dict[str, AttitudeFilter],
        *,
        history: int = 600,
    ) -> None:
        self.source = source
        self.tracks: dict[str, FilterTrack] = {
            name: FilterTrack(f, history) for name, f in filters.items()
        }
        self._lock = threading.Lock()
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self.running = False
        self.last_sample_t = 0.0

    def _run(self) -> None:
        try:
            for sample in self.source:
                if self._stop.is_set():
                    break
                with self._lock:
                    self.last_sample_t = sample.t
                    for track in self.tracks.values():
                        t0 = time.perf_counter()
                        q = track.filter.update(sample)
                        dt_us = (time.perf_counter() - t0) * 1e6
                        track.push(sample.t, q, dt_us)
        finally:
            self.running = False

    def start(self) -> None:
        self.running = True
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def snapshot(self) -> dict[str, dict]:
        """Thread-safe copy of each filter's current state for rendering."""
        with self._lock:
            return {
                name: {
                    "q": t.q.copy(),
                    "t": np.array(t.t_hist),
                    "euler": np.array(t.euler_hist) if t.euler_hist else np.empty((0, 3)),
                    "update_us": t.ema_update_us,
                }
                for name, t in self.tracks.items()
            }
