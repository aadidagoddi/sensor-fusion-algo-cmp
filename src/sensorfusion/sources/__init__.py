"""IMU data sources: simulated, CSV replay, and live BLE.

The BLE source is imported lazily because it requires the optional ``bleak``
dependency; importing this package does not pull it in.
"""

from .base import Source
from .calibrated import CalibratedSource
from .simulated import SimulatedSource

__all__ = [
    "Source",
    "SimulatedSource",
    "CalibratedSource",
    "ReplaySource",
    "BLESource",
]


def __getattr__(name: str):
    if name == "ReplaySource":
        from .replay import ReplaySource

        return ReplaySource
    if name == "BLESource":
        from .ble import BLESource

        return BLESource
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
