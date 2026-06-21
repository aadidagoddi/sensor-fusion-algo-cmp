"""Live BLE source for the XIAO nRF52840 Sense (requires ``bleak``).

``bleak`` is asyncio-based; the rest of the app is synchronous. We bridge the two
by running the BLE client in a background thread with its own event loop and
pushing parsed :class:`~sensorfusion.types.IMUSample` objects onto a thread-safe
queue that ``_generate`` drains. This keeps the consumer (viz / benchmark) simple
and identical across all source types.
"""

from __future__ import annotations

import asyncio
import queue
import threading
from collections.abc import Iterator

from .. import protocol
from ..types import IMUSample
from .base import Source

_SENTINEL = object()  # signals end-of-stream on the queue


class BLESource(Source):
    """Stream IMU samples from the board over BLE notifications.

    Parameters
    ----------
    address
        BLE address/UUID of the board. If ``None``, scan for a device named
        :data:`sensorfusion.protocol.DEVICE_NAME`.
    name
        Advertised name to scan for when ``address`` is not given.
    timeout
        Seconds to wait for the *next* sample (once streaming) before assuming
        the link dropped.
    scan_timeout
        Seconds to scan for the board during discovery (when no address given).
    """

    def __init__(
        self,
        *,
        address: str | None = None,
        name: str = protocol.DEVICE_NAME,
        timeout: float = 5.0,
        scan_timeout: float = 8.0,
    ) -> None:
        # BLE notifications already arrive in real time and the queue.get blocks
        # until the next one, so no extra wall-clock pacing is needed.
        super().__init__(realtime=False)
        self.address = address
        self.name = name
        self.timeout = float(timeout)
        self.scan_timeout = float(scan_timeout)
        self._queue: queue.Queue = queue.Queue(maxsize=2048)
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._error: BaseException | None = None

    # -- BLE client coroutine (runs in the background thread) ---------------
    async def _discover(self):
        """Find the board by its unique service UUID, falling back to name.

        Returns the ``BLEDevice`` object (not just the address): on Windows/WinRT,
        connecting via the discovered device reuses the scan session, whereas
        reconnecting by address string right after a scan can silently fail to
        deliver notifications.

        The board's advertising packet is full (128-bit service UUID), so the
        name can be truncated (e.g. "XIAO-" instead of "XIAO-IMU"). Matching on
        the service UUID is the reliable path; the name prefix is a fallback that
        tolerates the truncation.
        """
        from bleak import BleakScanner

        svc = protocol.SERVICE_UUID.lower()
        found = await BleakScanner.discover(timeout=self.scan_timeout, return_adv=True)
        for dev, adv in found.values():
            if svc in [u.lower() for u in (adv.service_uuids or [])]:
                return dev
            name = dev.name or adv.local_name or ""
            # Handle truncated advertised names (name is a prefix of self.name).
            if len(name) >= 4 and (name.startswith(self.name) or self.name.startswith(name)):
                return dev
        raise RuntimeError(
            f"no BLE device advertising service {protocol.SERVICE_UUID} or named "
            f"{self.name!r} found; pass address=..."
        )

    async def _run_client(self) -> None:
        from bleak import BleakClient

        target = self.address or await self._discover()

        def on_notify(_char, data: bytearray) -> None:
            try:
                self._queue.put_nowait(protocol.parse_packet(bytes(data)))
            except queue.Full:
                pass  # drop samples rather than block the BLE callback

        async with BleakClient(target) as client:
            await client.start_notify(protocol.IMU_CHAR_UUID, on_notify)
            while not self._stop.is_set():
                await asyncio.sleep(0.1)
            await client.stop_notify(protocol.IMU_CHAR_UUID)

    def _thread_main(self) -> None:
        try:
            asyncio.run(self._run_client())
        except BaseException as exc:  # surface to the consumer thread
            self._error = exc
        finally:
            self._queue.put(_SENTINEL)

    # -- Source interface ---------------------------------------------------
    def _generate(self) -> Iterator[IMUSample]:
        self._thread = threading.Thread(target=self._thread_main, daemon=True)
        self._thread.start()
        # The first sample only arrives after scanning + connecting + GATT setup,
        # so give it a generous startup budget; subsequent samples use `timeout`.
        first = True
        startup_timeout = self.scan_timeout + 15.0
        try:
            while True:
                try:
                    item = self._queue.get(timeout=startup_timeout if first else self.timeout)
                except queue.Empty:
                    where = "connect to" if first else "receive samples from"
                    raise TimeoutError(f"timed out waiting to {where} the BLE board")
                if item is _SENTINEL:
                    if self._error is not None:
                        raise self._error
                    return
                first = False
                yield item
        finally:
            self.stop()

    def stop(self) -> None:
        """Signal the BLE thread to disconnect and wait for it to finish."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
