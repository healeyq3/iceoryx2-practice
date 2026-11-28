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
"""

import socket
from collections.abc import Mapping
from typing import Any, cast, final, override

from larry.mavlink.codec import to_frame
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

type Address = tuple[str, int]
MAX_DATAGRAM = 65_535


def parse_address(text: str) -> Address:
    host, sep, port = text.rpartition(":")
    if not sep or not host or not port.isdigit() or not 0 < int(port) < 65_536:
        raise ValueError(f"expected 'host:port', got {text!r}")
    return host, int(port)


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

    def _address(self, service: str, payload: type[Any]) -> Address:
        if payload is not MavlinkFrame:
            raise TypeError(f"link service {service!r}: only MavlinkFrame crosses a UDP link, not {payload.__name__}")
        if service not in self._addresses:
            raise KeyError(f"{service!r} is not a link service; links: {sorted(self._addresses)}")
        return self._addresses[service]

    @override
    def stream_reader[T: Message](self, port: StreamIn[T]) -> AbstractStreamReader[T]:
        return cast(AbstractStreamReader[T], _FrameReader(self._address(port.service, port.type), port.depth))

    @override
    def stream_writer[T: Message](self, port: StreamOut[T]) -> AbstractStreamWriter[T]:
        return cast(AbstractStreamWriter[T], _FrameWriter(self._address(port.service, port.type)))

    @override
    def event_reader(self, port: EventIn[Any]) -> AbstractEventReader:
        raise TypeError(f"{port.service!r}: events cannot cross a link")

    @override
    def event_writer(self, port: EventOut[Any]) -> AbstractEventWriter:
        raise TypeError(f"{port.service!r}: events cannot cross a link")
