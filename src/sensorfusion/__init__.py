"""High-performance IMU sensor fusion, three algorithms compared in parallel.

Algorithms (all implemented from scratch, 6-axis / accel+gyro variants):
    * Complementary filter
    * Madgwick filter (gradient-descent)
    * Extended Kalman Filter (quaternion state)

See ``docs/`` for the math behind each one.
"""

from .types import IMUSample

__all__ = ["IMUSample"]
__version__ = "0.1.0"
