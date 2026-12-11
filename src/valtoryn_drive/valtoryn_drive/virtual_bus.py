"""Virtual CAN bus for HIL and unit testing.

Delivers :class:`CanFrame` objects between registered nodes in-process.
Optionally records every frame for assertions. ``VirtualCanBus`` has the
same send/subscribe surface as ``SocketCanBus`` so the drive daemon and
drives cannot tell which transport they are on.
"""
from __future__ import annotations

import time
from typing import Callable

from .canopen import CanFrame

RxCallback = Callable[[CanFrame], None]


class VirtualCanBus:
    """In-process CAN bus with deterministic, synchronous delivery."""

    def __init__(self, name: str = "virtual0", log: bool = False) -> None:
        self.name = name
        self._subscribers: dict[int, list[RxCallback]] = {}
        self._wildcard: list[RxCallback] = []
        self.frames: list[CanFrame] = [] if log else []
        self._log_enabled = log
        self._closed = False

    @property
    def closed(self) -> bool:
        return self._closed

    def subscribe(self, arbitration_id: int, callback: RxCallback) -> None:
        """Register ``callback`` for frames with exactly ``arbitration_id``."""
        self._subscribers.setdefault(arbitration_id, []).append(callback)

    def subscribe_all(self, callback: RxCallback) -> None:
        """Register ``callback`` for every frame on the bus."""
        self._wildcard.append(callback)

    def send(self, frame: CanFrame) -> None:
        if self._closed:
            raise RuntimeError("bus is closed")
        stamped = CanFrame(
            arbitration_id=frame.arbitration_id,
            data=frame.data,
            timestamp=frame.timestamp or time.monotonic(),
            extended_id=frame.extended_id,
        )
        if self._log_enabled:
            self.frames.append(stamped)
        for cb in self._wildcard:
            cb(stamped)
        for cb in self._subscribers.get(stamped.arbitration_id, []):
            cb(stamped)

    def close(self) -> None:
        self._closed = True
        self._subscribers.clear()
        self._wildcard.clear()


class SocketCanBus:
    """SocketCAN transport backed by python-can (unvalidated on hardware).

    Opens a python-can SocketCAN bus, supports per-COB-ID and wildcard
    subscription and dispatches received frames from a notifier thread; the
    master-side ``PhysicalCiA402Drive`` consumes it. The receive/dispatch path
    needs a real interface and is not covered by the offline tests, and no
    physical run has been recorded, so it must not be treated as a validated
    physical backend. Requires python-can and a configured interface.
    """

    def __init__(self, channel: str, bitrate: int = 500_000) -> None:
        try:
            import can  # type: ignore
        except ImportError as exc:  # pragma: no cover - depends on host
            raise RuntimeError(
                "python-can is required for the socketcan bus; "
                "install it (pip install python-can) or use --bus virtual"
            ) from exc
        self._can = can.Bus(
            interface="socketcan", channel=channel, bitrate=bitrate
        )
        self.name = f"socketcan:{channel}"
        self._notifier = None
        self._closed = False
        self._subscribers: dict[int, list[RxCallback]] = {}
        self._wildcard: list[RxCallback] = []

    @property
    def closed(self) -> bool:
        return self._closed

    def subscribe(self, arbitration_id: int, callback: RxCallback) -> None:
        """Register ``callback`` for frames with exactly ``arbitration_id``."""
        self._subscribers.setdefault(arbitration_id, []).append(callback)

    def subscribe_all(self, callback: RxCallback) -> None:
        """Register ``callback`` for every frame; starts the rx notifier once."""
        self._wildcard.append(callback)
        self._ensure_notifier()

    def _ensure_notifier(self) -> None:
        if self._notifier is not None:
            return
        import can  # type: ignore

        self._notifier = can.Notifier(self._can, [self._dispatch])

    def _dispatch(self, msg) -> None:  # pragma: no cover - hardware path
        frame = self._to_frame(msg)
        for callback in list(self._wildcard):
            callback(frame)
        for callback in list(self._subscribers.get(frame.arbitration_id, [])):
            callback(frame)

    @staticmethod
    def _to_frame(msg) -> CanFrame:  # pragma: no cover - hardware path
        return CanFrame(
            arbitration_id=msg.arbitration_id,
            data=bytes(msg.data),
            timestamp=time.monotonic(),
            extended_id=msg.is_extended_id,
        )

    def send(self, frame: CanFrame) -> None:
        import can  # type: ignore

        msg = can.Message(
            arbitration_id=frame.arbitration_id,
            data=frame.data,
            is_extended_id=frame.extended_id,
            timestamp=frame.timestamp,
        )
        self._can.send(msg)

    def close(self) -> None:
        self._closed = True
        if self._notifier is not None:
            self._notifier.stop()
        self._can.shutdown()


def open_bus(
    spec: str, bitrate: int = 500_000
) -> VirtualCanBus | SocketCanBus:
    """Open a bus from a spec string: ``virtual[:name]`` or ``socketcan:IFACE``."""
    if spec == "virtual" or spec.startswith("virtual:"):
        name = spec.split(":", 1)[1] if ":" in spec else "virtual0"
        return VirtualCanBus(name=name, log=True)
    if spec.startswith("socketcan:"):
        return SocketCanBus(spec.split(":", 1)[1], bitrate=bitrate)
    raise ValueError(f"unknown bus spec '{spec}' (expected virtual or socketcan:IFACE)")
