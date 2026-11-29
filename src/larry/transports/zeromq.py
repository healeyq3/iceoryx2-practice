"""ZeroMQ transport: messages over sockets (ipc:// here; tcp:// works across hosts).

Maps larry.ports semantics onto ZMQ PUB/SUB, one endpoint per (service, kind):
    ipc://<dir>/<service>.stream    ipc://<dir>/<service>.event
Frames: [kind (D=data | E=end of tick), tick seq (int64), type name, payload].

What ZMQ does NOT give you, compared with iceoryx2, and what this module adds:

1. Discovery. A writer binds its service endpoint and readers connect to it, so
   there is at most ONE writer per service. (Careful: a second ipc:// bind does
   not fail; it silently steals the endpoint. `Network.claim` checks.) iceoryx2 finds
   peers through shared memory; ZMQ needs a convention, a broker, or a registry.
2. Type safety. Bytes carry no type. Each frame carries the type name, and
   readers check it and the size (iceoryx2 checks name, size, and alignment).
3. Late joining ("slow joiner"). A SUB receives nothing until its subscription
   reaches the PUB, which happens asynchronously after connect. `Network.ready()`
   waits until every writer has seen its expected readers (counted in this
   process). Free-running processes skip this and may lose their first messages.
4. Synchronous delivery. A message written now may not be readable yet: ZMQ
   delivers on background I/O threads. So in lockstep, "all reads see y^{k-1}"
   needs end-of-tick markers (docs/lockstep.md §4; docs/about-larry.md §7):
   writers send E(k) after tick k; a lockstep reader's k-th take blocks until it
   has E(k-1), then returns the data tagged ≤ k-1. Free-running readers just drain.

Readers return owned copies (decoded from bytes), as larry.ports requires.
"""

import ctypes
import os
import socket as socketlib
import struct
import tempfile
import weakref
from typing import Any, final, override

import zmq

from larry.message import Message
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
from larry.transports.tick import TickGate

_DATA, _END = b"D", b"E"
_I64 = struct.Struct("<q")
_EVENT_TYPE = b"event"
DEFAULT_DIR = "/tmp/larry-zmq"


@final
class Network:
    """The ZMQ sockets of one process. Share one Network between all transports
    in a process (like transports.memory.Bus)."""

    __slots__ = ('dir', 'lockstep', 'timeout_ms', 'ctx', '_sockets', '_bound_paths', '_writers', '_readers', '__weakref__')  # pyright: ignore[reportUninitializedInstanceVariable]  # __weakref__ is filled by Python; needed for weakref.finalize

    def __init__(self, endpoint_dir: str | None = None, *, lockstep: bool = False, timeout_s: float = 5.0) -> None:
        self.dir = endpoint_dir if endpoint_dir is not None else tempfile.mkdtemp(prefix="larry-zmq-")
        os.makedirs(self.dir, exist_ok=True)
        self.lockstep = lockstep
        self.timeout_ms = int(timeout_s * 1000)
        self.ctx = zmq.Context()
        # zmq.Context.term() blocks until every socket is closed. pyzmq tracks
        # sockets weakly, so at teardown it can miss some and hang forever. We
        # keep strong references and close them ourselves.
        self._sockets: list[zmq.Socket[bytes]] = []
        self._bound_paths: set[str] = set()
        weakref.finalize(self, _shutdown, self.ctx, self._sockets)
        self._writers: dict[str, _Writer] = {}
        self._readers: dict[str, int] = {}

    def transport(self, node_name: str) -> "ZmqTransport":
        return ZmqTransport(self, node_name)

    def endpoint(self, service: str, kind: str) -> str:
        return f"ipc://{self.dir}/{service}.{kind}"

    def has_writer(self, endpoint: str) -> bool:
        return endpoint in self._writers

    def add_writer(self, w: "_Writer") -> None:
        self._writers[w.endpoint] = w

    def add_reader(self, endpoint: str) -> None:
        self._readers[endpoint] = self._readers.get(endpoint, 0) + 1

    def ready(self) -> None:
        """Block until every local writer has heard from all local readers."""
        for endpoint, w in self._writers.items():
            w.wait_subscribers(self._readers.get(endpoint, 0), self.timeout_ms)

    def socket(self, kind: int) -> "zmq.Socket[bytes]":
        sock: zmq.Socket[bytes] = self.ctx.socket(kind)
        sock.setsockopt(zmq.LINGER, 0)
        self._sockets.append(sock)
        return sock

    def claim(self, endpoint: str) -> None:
        """Refuse a second writer on an endpoint (see module docstring, point 1).

        ipc:// bind does NOT fail when the path exists: libzmq unlinks the file
        and takes over, silently cutting off the first writer. So check: in this
        process by bookkeeping, across processes by trying to connect.
        """
        path = endpoint.removeprefix("ipc://")
        if path in self._bound_paths or _unix_socket_is_live(path):
            raise RuntimeError(f"{endpoint}: already has a writer; ZMQ allows one bind per endpoint")
        self._bound_paths.add(path)

    def close(self) -> None:
        _shutdown(self.ctx, self._sockets)


def _shutdown(ctx: zmq.Context[Any], sockets: list[Any]) -> None:
    for sock in sockets:
        sock.close(linger=0)
    sockets.clear()
    ctx.term()


def _unix_socket_is_live(path: str) -> bool:
    if not os.path.exists(path):
        return False
    probe = socketlib.socket(socketlib.AF_UNIX, socketlib.SOCK_STREAM)
    try:
        probe.connect(path)
        return True  # someone is listening
    except OSError:
        return False  # stale file from a dead process: safe to take over
    finally:
        probe.close()


@final
class _Writer:
    __slots__ = ('endpoint', '_type_name', '_sock', 'seq', '_subscribers')

    def __init__(self, net: Network, endpoint: str, type_name: bytes) -> None:
        self.endpoint = endpoint
        self._type_name = type_name
        net.claim(endpoint)
        self._sock = net.socket(zmq.XPUB)
        self._sock.setsockopt(zmq.XPUB_VERBOSE, 1)  # report every subscriber, not just the first
        self._sock.setsockopt(zmq.SNDHWM, 0)  # no silent drops on the send side
        self._sock.bind(endpoint)
        self.seq = 0
        self._subscribers = 0

    def send(self, payload: bytes) -> None:
        self._sock.send_multipart([_DATA, _I64.pack(self.seq), self._type_name, payload])

    def end_tick(self) -> None:
        self._sock.send_multipart([_END, _I64.pack(self.seq), self._type_name, b""])
        self.seq += 1

    def wait_subscribers(self, n: int, timeout_ms: int) -> None:
        while self._subscribers < n:
            if not self._sock.poll(timeout_ms):
                raise TimeoutError(f"{self.endpoint}: {self._subscribers}/{n} readers subscribed")
            if self._sock.recv()[:1] == b"\x01":  # XPUB delivers subscribe messages as 0x01 + topic
                self._subscribers += 1


@final
class _Reader:
    __slots__ = ('_net', 'endpoint', '_type_name', '_size', '_sock', '_gate', '_arrived')

    def __init__(self, net: Network, endpoint: str, type_name: bytes, size: int | None) -> None:
        self._net = net
        self.endpoint = endpoint
        self._type_name = type_name
        self._size = size
        self._sock = net.socket(zmq.SUB)
        self._sock.setsockopt(zmq.RCVHWM, 0)
        self._sock.connect(endpoint)  # fine before the writer binds; ZMQ retries
        self._sock.setsockopt(zmq.SUBSCRIBE, b"")
        # lockstep: tick-gated (larry.transports.tick); free-running: everything that arrived
        self._gate: TickGate[bytes] | None = TickGate(endpoint) if net.lockstep else None
        self._arrived: list[bytes] = []

    def _recv(self, timeout_ms: int) -> bool:
        if not self._sock.poll(timeout_ms):
            return False
        kind, seq_b, type_name, payload = self._sock.recv_multipart()
        if type_name != self._type_name:
            raise TypeError(f"{self.endpoint}: got {type_name!r}, expected {self._type_name!r}")
        if self._size is not None and kind == _DATA and len(payload) != self._size:
            raise TypeError(f"{self.endpoint}: payload is {len(payload)} bytes, expected {self._size}")
        (seq,) = _I64.unpack(seq_b)
        if self._gate is None:
            if kind == _DATA:
                self._arrived.append(payload)
        elif kind == _END:
            self._gate.end(seq)
        else:
            self._gate.data(seq, payload)
        return True

    def collect(self) -> list[bytes]:
        """Payloads for this take (see module docstring, point 4)."""
        if self._gate is None:
            while self._recv(0):
                pass
            ready, self._arrived = self._arrived, []
            return ready
        if self._net.has_writer(self.endpoint):  # the k-th take wants everything up to tick k-1
            while not self._gate.complete:
                if not self._recv(self._net.timeout_ms):
                    raise TimeoutError(f"{self.endpoint}: no end-of-tick {self._gate.need}")
        return self._gate.release()


@final
class _StreamReader[T: Message](AbstractStreamReader[T]):
    __slots__ = ('_reader', '_type', '_depth')

    def __init__(self, reader: _Reader, payload_type: type[T], depth: int) -> None:
        self._reader = reader
        self._type = payload_type
        self._depth = depth

    @override
    def take(self) -> tuple[T, ...]:
        msgs = [self._type.from_buffer_copy(p) for p in self._reader.collect()]
        return tuple(msgs[-self._depth :])  # beyond depth, the oldest are dropped


@final
class _StreamWriter[T: Message](AbstractStreamWriter[T]):
    __slots__ = ('_writer',)

    def __init__(self, writer: _Writer) -> None:
        self._writer = writer

    @override
    def write(self, msg: T) -> None:
        self._writer.send(bytes(msg))  # pyright: ignore[reportArgumentType]  # ctypes buffer protocol


@final
class _EventReader(AbstractEventReader):
    __slots__ = ('_reader',)

    def __init__(self, reader: _Reader) -> None:
        self._reader = reader

    @override
    def take(self) -> tuple[int, ...]:
        return tuple(sorted({_I64.unpack(p)[0] for p in self._reader.collect()}))


@final
class _EventWriter(AbstractEventWriter):
    __slots__ = ('_writer',)

    def __init__(self, writer: _Writer) -> None:
        self._writer = writer

    @override
    def write(self, event_id: int) -> None:
        self._writer.send(_I64.pack(event_id))


@final
class ZmqTransport(AbstractTransport):
    """One node's sockets. Implements larry.runtime.TickSync."""

    __slots__ = ('_net', 'node_name', '_writers')

    def __init__(self, net: Network, node_name: str) -> None:
        self._net = net
        self.node_name = node_name
        self._writers: list[_Writer] = []

    def _reader(self, endpoint: str, type_name: bytes, size: int | None) -> _Reader:
        self._net.add_reader(endpoint)
        return _Reader(self._net, endpoint, type_name, size)

    def _writer(self, endpoint: str, type_name: bytes) -> _Writer:
        w = _Writer(self._net, endpoint, type_name)
        self._net.add_writer(w)
        self._writers.append(w)
        return w

    @override
    def stream_reader[T: Message](self, port: StreamIn[T]) -> _StreamReader[T]:
        name, size = _type_info(port.type)
        return _StreamReader(self._reader(self._net.endpoint(port.service, "stream"), name, size), port.type, port.depth)

    @override
    def stream_writer[T: Message](self, port: StreamOut[T]) -> _StreamWriter[T]:
        name, _ = _type_info(port.type)
        return _StreamWriter(self._writer(self._net.endpoint(port.service, "stream"), name))

    @override
    def event_reader(self, port: EventIn[Any]) -> _EventReader:
        return _EventReader(self._reader(self._net.endpoint(port.service, "event"), _EVENT_TYPE, None))

    @override
    def event_writer(self, port: EventOut[Any]) -> _EventWriter:
        return _EventWriter(self._writer(self._net.endpoint(port.service, "event"), _EVENT_TYPE))

    # --- larry.runtime.TickSync ---
    def ready(self) -> None:
        self._net.ready()

    def end_tick(self) -> None:
        for w in self._writers:
            w.end_tick()


def _type_info(t: type[Any]) -> tuple[bytes, int]:
    return t.type_name().encode(), ctypes.sizeof(t)  # IDL name, e.g. b"larry::Distance"
