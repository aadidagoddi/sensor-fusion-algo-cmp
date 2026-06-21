"""Attitude filters: complementary, Madgwick, and EKF (all 6-axis, from scratch)."""

from .base import AttitudeFilter
from .complementary import ComplementaryFilter
from .ekf import EKFFilter
from .madgwick import MadgwickFilter

#: Maps short keys to filter classes, used by the CLI/app/benchmark.
FILTERS = {
    "complementary": ComplementaryFilter,
    "madgwick": MadgwickFilter,
    "ekf": EKFFilter,
}

__all__ = [
    "AttitudeFilter",
    "ComplementaryFilter",
    "MadgwickFilter",
    "EKFFilter",
    "FILTERS",
]
