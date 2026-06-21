"""Replay IMU samples from a CSV log.

CSV columns (header required): ``t, ax, ay, az, gx, gy, gz`` with accel in g and
gyro in rad/s — the same units as :class:`~sensorfusion.types.IMUSample`. This is
the format written by ``sensorfusion record`` so a real BLE session can be
captured once and then replayed deterministically into the filters/benchmarks.
"""

from __future__ import annotations

import csv
from collections.abc import Iterator
from pathlib import Path

import numpy as np

from ..types import IMUSample
from .base import Source

CSV_HEADER = ["t", "ax", "ay", "az", "gx", "gy", "gz"]


class ReplaySource(Source):
    """Yield samples parsed from a CSV file produced by the recorder."""

    def __init__(self, path: str | Path, *, realtime: bool = False) -> None:
        super().__init__(realtime=realtime)
        self.path = Path(path)

    def _generate(self) -> Iterator[IMUSample]:
        with self.path.open("r", newline="") as fh:
            reader = csv.DictReader(fh)
            for row in reader:
                yield IMUSample(
                    t=float(row["t"]),
                    accel=np.array(
                        [float(row["ax"]), float(row["ay"]), float(row["az"])]
                    ),
                    gyro=np.array(
                        [float(row["gx"]), float(row["gy"]), float(row["gz"])]
                    ),
                )


def write_csv(path: str | Path, samples: Iterator[IMUSample]) -> int:
    """Write samples to ``path`` in replay CSV format. Returns the count."""
    n = 0
    with Path(path).open("w", newline="") as fh:
        writer = csv.writer(fh)
        writer.writerow(CSV_HEADER)
        for s in samples:
            writer.writerow(
                [
                    f"{s.t:.6f}",
                    *(f"{v:.8f}" for v in s.accel),
                    *(f"{v:.8f}" for v in s.gyro),
                ]
            )
            n += 1
    return n
