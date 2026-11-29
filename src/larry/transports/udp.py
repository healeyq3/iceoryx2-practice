"""UDP link transport: MAVLink frames between computers (docs/bridges.md).

The I/O half of a bridge. A link service ([links] in config) is one direction
of one link: its writer sends each MavlinkFrame's bytes as one datagram to the
service's address, and its reader binds that address. The datagram is pure
MAVLink, so a real control unit or ground station can be on the other end.

Same stream semantics as every transport (larry.ports): a reader gets the
frames since its last take, oldest first, at most `depth` (the oldest are
dropped). Plus what UDP adds: datagrams can be lost or reordered, and a frame
that comes off the wire has `header.stamp_ns == 0` (the wire has no such field).
Events cannot cross a link: TypeError.

`LockstepUdpLink`: the same datagrams, plus a `LARRY_TICK` end-of-tick marker
per tick and direction (docs/bridges.md §6), for lockstep across processes
(larry.cosim). The marker brackets the tick's frames, so the frames need no tick
stamp of their own. It also carries their header stamp, which the wire has no
field for, so a reader restores the frames exactly as the writer wrote them. A
lockstep link must be reliable (loopback): a lost datagram raises LockstepError.
"""

import select
import socket
import time
from collections.abc import Mapping
from typing import Any, cast, final, override

from larry.mavlink import dialect
from larry.mavlink.codec import LOCKSTEP, decode, encode, frame_bytes, to_frame
from larry.message import Message
from larry.messages import MavlinkFrame
from larry.ports import (
    AbstractEventReader,
    AbstractEventWriter,
    AbstractStreamReader,
    AbstractStreamWriter,
    AbstractTransport,
    EventIn,
    EventOut,
    StreamIn,
    StreamOut,
)
from larry.transports.tick import LockstepError, TickGate

type Address = tuple[str, int]
MAX_DATAGRAM = 65_535


def parse_address(text: str) -> Address:
    host, sep, port = text.rpartition(":")
    if not sep or not host or not port.isdigit() or not 0 < int(port) < 65_536:
        raise ValueError(f"expected 'host:port', got {text!r}")
    return host, int(port)


def link_address(addresses: Mapping[str, Address], service: str, payload: type[Any]) -> Address:
    """The address of a link service. Only MavlinkFrame streams cross a link."""
    if payload is not MavlinkFrame:
        raise TypeError(f"link service {service!r}: only MavlinkFrame crosses a UDP link, not {payload.__name__}")
    if service not in addresses:
        raise KeyError(f"{service!r} is not a link service; links: {sorted(addresses)}")
    return addresses[service]


@final
class _FrameReader(AbstractStreamReader[MavlinkFrame]):
    __slots__ = ("_sock", "_depth")

    def __init__(self, address: Address, depth: int) -> None:
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind(address)
        self._sock.setblocking(False)
        self._depth = depth

    @override
    def take(self) -> tuple[MavlinkFrame, ...]:
        out: list[MavlinkFrame] = []
        while True:
            try:
                data = self._sock.recv(MAX_DATAGRAM)
            except BlockingIOError:
                break
            try:
                out.append(to_frame(data, 0))
            except ValueError:
                continue  # oversized datagram: not a MAVLink frame
        return tuple(out[-self._depth :])


@final
class _FrameWriter(AbstractStreamWriter[MavlinkFrame]):
    __slots__ = ("_sock", "_address")

    def __init__(self, address: Address) -> None:
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._address = address

    @override
    def write(self, msg: MavlinkFrame) -> None:
        try:
            self._sock.sendto(bytes(msg.data[: msg.length]), self._address)
        except OSError:
            pass  # a link drops what it cannot deliver; the protocol above retries


@final
class UdpLink(AbstractTransport):
    """Link services -> UDP addresses. Only `MavlinkFrame` streams."""

    __slots__ = ("_addresses",)

    def __init__(self, addresses: Mapping[str, Address]) -> None:
        self._addresses = dict(addresses)

    @override
    def stream_reader[T: Message](self, port: StreamIn[T]) -> AbstractStreamReader[T]:
        return cast(AbstractStreamReader[T], _FrameReader(link_address(self._addresses, port.service, port.type), port.depth))

    @override
    def stream_writer[T: Message](self, port: StreamOut[T]) -> AbstractStreamWriter[T]:
        return cast(AbstractStreamWriter[T], _FrameWriter(link_address(self._addresses, port.service, port.type)))

    @override
    def event_reader(self, port: EventIn[Any]) -> AbstractEventReader:
        raise TypeError(f"{port.service!r}: events cannot cross a link")

    @override
    def event_writer(self, port: EventOut[Any]) -> AbstractEventWriter:
        raise TypeError(f"{port.service!r}: events cannot cross a link")


# --- lockstep ---------------------------------------------------------------------


@final
class _LockstepFrameReader(AbstractStreamReader[MavlinkFrame]):
    """`take` blocks until the writer's previous tick is complete (its LARRY_TICK arrived)."""

    __slots__ = ("_sock", "_depth", "_gate", "_open", "_timeout_s")

    def __init__(self, address: Address, depth: int, where: str, timeout_s: float) -> None:
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind(address)
        self._sock.setblocking(False)
        self._depth = depth
        self._gate: TickGate[MavlinkFrame] = TickGate(where)
        self._open: list[bytes] = []  # frames of the writer's current tick: before its marker
        self._timeout_s = timeout_s

    def _on_datagram(self, data: bytes) -> None:
        msg = decode(data)
        if not isinstance(msg, dialect.MAVLink_larry_tick_message):
            self._open.append(data)
            return
        if msg.frames != len(self._open):
            raise LockstepError(
                f"{self._gate.where}: tick {msg.tick} has {msg.frames} frames, {len(self._open)} arrived "
                "(a lockstep link must be reliable)"
            )
        for d in self._open:
            self._gate.data(msg.tick, to_frame(d, msg.stamp_ns))
        self._gate.end(msg.tick)
        self._open = []

    def _drain(self) -> None:
        while True:
            try:
                self._on_datagram(self._sock.recv(MAX_DATAGRAM))
            except BlockingIOError:
                return

    @override
    def take(self) -> tuple[MavlinkFrame, ...]:
        deadline = time.monotonic() + self._timeout_s  # a transport timeout, not logic time
        self._drain()
        while not self._gate.complete:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(
                    f"{self._gate.where}: no LARRY_TICK {self._gate.need} within {self._timeout_s} s "
                    "(the writer's process stopped, or is stuck)"
                )
            select.select([self._sock], [], [], remaining)
            self._drain()
        return tuple(self._gate.release()[-self._depth :])


@final
class _LockstepFrameWriter(AbstractStreamWriter[MavlinkFrame]):
    __slots__ = ("_sock", "_address", "_where", "tick", "_frames", "_stamp")

    def __init__(self, address: Address, where: str) -> None:
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._address = address
        self._where = where
        self.tick = 0
        self._frames = 0
        self._stamp: int = 0

    @override
    def write(self, msg: MavlinkFrame) -> None:
        stamp = int(msg.header.stamp_ns)
        if self._frames and stamp != self._stamp:
            raise LockstepError(f"{self._where}: frames of one tick must share one stamp, got {self._stamp} and {stamp}")
        self._sock.sendto(frame_bytes(msg), self._address)  # no `except OSError`: lockstep needs every frame
        self._frames, self._stamp = self._frames + 1, stamp

    def end_tick(self) -> None:
        marker = dialect.MAVLink_larry_tick_message(self.tick, self._stamp, self._frames)
        self._sock.sendto(encode(marker, LOCKSTEP, self.tick), self._address)
        self.tick, self._frames, self._stamp = self.tick + 1, 0, 0


@final
class LockstepUdpLink(AbstractTransport):
    """Link services -> UDP addresses, with end-of-tick markers. Implements larry.runtime.TickSync.
    One per node, like every transport: `end_tick` ends this node's writers."""

    __slots__ = ("_addresses", "_timeout_s", "_writers")

    def __init__(self, addresses: Mapping[str, Address], *, timeout_s: float = 10.0) -> None:
        self._addresses = dict(addresses)
        self._timeout_s = timeout_s
        self._writers: list[_LockstepFrameWriter] = []

    @override
    def stream_reader[T: Message](self, port: StreamIn[T]) -> AbstractStreamReader[T]:
        address = link_address(self._addresses, port.service, port.type)
        return cast(AbstractStreamReader[T], _LockstepFrameReader(address, port.depth, port.service, self._timeout_s))

    @override
    def stream_writer[T: Message](self, port: StreamOut[T]) -> AbstractStreamWriter[T]:
        writer = _LockstepFrameWriter(link_address(self._addresses, port.service, port.type), port.service)
        self._writers.append(writer)
        return cast(AbstractStreamWriter[T], writer)

    @override
    def event_reader(self, port: EventIn[Any]) -> AbstractEventReader:
        raise TypeError(f"{port.service!r}: events cannot cross a link")

    @override
    def event_writer(self, port: EventOut[Any]) -> AbstractEventWriter:
        raise TypeError(f"{port.service!r}: events cannot cross a link")

    # --- larry.runtime.TickSync ---
    def ready(self) -> None:
        pass  # readers bind at creation; the runner's start barrier orders that before any write

    def end_tick(self) -> None:
        for w in self._writers:
            w.end_tick()
