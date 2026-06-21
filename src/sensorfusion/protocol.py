"""BLE wire protocol — the single source of truth shared with the firmware.

The XIAO nRF52840 Sense advertises a custom GATT service with one notify
characteristic. Each notification carries one packed IMU sample:

    layout : little-endian  ``<I6h``  (16 bytes, fits the default 20-byte ATT payload)
        offset 0  uint32  millis   device millis() timestamp
        offset 4  int16   ax       accel X  (raw, scale ACCEL_SCALE_G  -> g)
        offset 6  int16   ay
        offset 8  int16   az
        offset 10 int16   gx       gyro X   (raw, scale GYRO_SCALE_DPS -> deg/s)
        offset 12 int16   gy
        offset 14 int16   gz

Fixed-point int16 keeps every packet inside a single un-fragmented BLE
notification, which matters for sustained high-rate streaming. The scales below
must match the ``ACCEL_SCALE_G`` / ``GYRO_SCALE_DPS`` constants in the firmware.
"""

from __future__ import annotations

import struct

import numpy as np

from .types import IMUSample

# 128-bit custom UUIDs (must match firmware).
SERVICE_UUID = "9a48ecba-2e92-082f-c079-9e75aae428b0"
IMU_CHAR_UUID = "9a48ecba-2e92-082f-c079-9e75aae428b1"

# Advertised device name (used to discover the board if no address is given).
DEVICE_NAME = "XIAO-IMU"

# Fixed-point scales. accel full-scale +/-8 g, gyro full-scale +/-2000 dps.
ACCEL_SCALE_G = 8.0 / 32768.0
GYRO_SCALE_DPS = 2000.0 / 32768.0

_DEG2RAD = np.pi / 180.0

PACKET_FORMAT = "<I6h"
PACKET_SIZE = struct.calcsize(PACKET_FORMAT)  # == 16


def parse_packet(data: bytes, *, t_offset: float = 0.0) -> IMUSample:
    """Decode one raw BLE notification payload into an :class:`IMUSample`.

    Parameters
    ----------
    data
        Exactly ``PACKET_SIZE`` bytes as sent by the firmware.
    t_offset
        Seconds to add to the device timestamp (e.g. to align the device's
        millis() clock to a host monotonic clock at connection time).
    """
    if len(data) < PACKET_SIZE:
        raise ValueError(f"short packet: {len(data)} < {PACKET_SIZE} bytes")
    millis, ax, ay, az, gx, gy, gz = struct.unpack(PACKET_FORMAT, data[:PACKET_SIZE])
    accel = np.array([ax, ay, az], dtype=np.float64) * ACCEL_SCALE_G
    gyro = np.array([gx, gy, gz], dtype=np.float64) * GYRO_SCALE_DPS * _DEG2RAD
    return IMUSample(t=millis / 1000.0 + t_offset, accel=accel, gyro=gyro)


def pack_packet(millis: int, accel_g: np.ndarray, gyro_dps: np.ndarray) -> bytes:
    """Encode a sample the way the firmware does (used by tests/simulators)."""
    a = np.clip(np.asarray(accel_g) / ACCEL_SCALE_G, -32768, 32767).astype(int)
    g = np.clip(np.asarray(gyro_dps) / GYRO_SCALE_DPS, -32768, 32767).astype(int)
    return struct.pack(
        PACKET_FORMAT, millis & 0xFFFFFFFF, a[0], a[1], a[2], g[0], g[1], g[2]
    )
