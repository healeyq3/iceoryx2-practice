"""In-memory transport: plain Python containers, for tests and the in-process sim.

The reference implementation of larry.core.ports semantics. It has no timing of
its own and no waiting (no AbstractWaiter): it serves only the sim conductor,
which decides when nodes step. Anything that works here but not on iceoryx2
(or the reverse) is a transport bug.

All transports made from one `Bus` see each other.
"""

from collections import deque
from dataclasses import dataclass, field
from typing import Any, final, override

from larry.core.message import Message
from larry.core.ports import Incoming, RequestId, Response
from larry.runtime.transport import (
    AbstractClient,
    AbstractEventReader,
    AbstractEventWriter,
    AbstractServer,
    AbstractStateReader,
    AbstractStateWriter,
    AbstractStreamReader,
    AbstractStreamWriter,
    AbstractTransport,
    Stored,
)


@final
@dataclass(slots=True)
class _RequestChannel:
    """One request service: the requests not yet taken by the server, and each client's replies not yet taken."""

    requests: list[Incoming[Any]] = field(default_factory=list[Incoming[Any]])
    replies: dict[str, list[Response[Any]]] = field(default_factory=dict[str, list[Response[Any]]])


@final
class Bus:
    """The shared medium of an in-process sim: every service's buffers, keyed by service name.

    One queue per (stream, reader), one slot per State, one pending set per (event, reader),
    one channel per request service. Each node gets its own MemoryTransport (`transport`),
    and all of them share these buffers. A service is bound to one kind and type on first use.
    """

    __slots__ = ("_types", "_streams", "_states", "_events", "_requests")

    def __init__(self) -> None:
        self._types: dict[str, object] = {}
        self._streams: dict[str, list[deque[Message]]] = {}
        self._states: dict[str, list[Stored[Message]]] = {}
        self._events: dict[str, list[set[int]]] = {}
        self._requests: dict[str, _RequestChannel] = {}

    def transport(self, node_name: str) -> "MemoryTransport":
        """A transport for one node (the name identifies it as a request client)."""
        return MemoryTransport(self, node_name)

    def _typed(self, service: str, kind: object) -> None:
        """Bind the service to a kind and message type on first use; raise TypeError on a mismatch later."""
        known = self._types.setdefault(service, kind)
        if known != kind:
            raise TypeError(f"service {service!r} carries {known}, not {kind}")

    def stream_queues(self, service: str, msg_type: type[Message]) -> list[deque[Message]]:
        """The readers' queues of a stream (a writer appends to each)."""
        self._typed(service, ("stream", msg_type))
        return self._streams.setdefault(service, [])

    def state_slot(self, service: str, msg_type: type[Message]) -> list[Stored[Message]]:
        """A list of length 0 (never written) or 1 (the latest value)."""
        self._typed(service, ("state", msg_type))
        return self._states.setdefault(service, [])

    def event_sets(self, service: str) -> list[set[int]]:
        """The readers' pending id sets of an event service (a writer adds to each)."""
        self._typed(service, "event")
        return self._events.setdefault(service, [])

    def request_channel(self, service: str, q: type[Message], r: type[Message]) -> _RequestChannel:
        """The channel shared by the server and all clients of a request service."""
        self._typed(service, ("request", q, r))
        return self._requests.setdefault(service, _RequestChannel())


@final
class _StreamReader[M: Message](AbstractStreamReader[M]):
    __slots__ = ("_queue",)

    def __init__(self, queue: deque[M]) -> None:
        self._queue = queue

    @override
    def take(self) -> tuple[M, ...]:
        out = tuple(self._queue)
        self._queue.clear()
        return out


@final
class _StreamWriter[M: Message](AbstractStreamWriter[M]):
    __slots__ = ("_queues",)

    def __init__(self, queues: list[deque[Message]]) -> None:
        self._queues = queues

    @override
    def write(self, t_ns: int, msg: M) -> None:
        for q in self._queues:
            q.append(msg.copy())


@final
class _StateReader[M: Message](AbstractStateReader[M]):
    __slots__ = ("_slot",)

    def __init__(self, slot: list[Stored[Message]]) -> None:
        self._slot = slot

    @override
    def read(self) -> Stored[M] | None:
        if not self._slot:
            return None
        s = self._slot[0]
        return Stored(s.value.copy(), s.t_ns, s.seq)  # pyright: ignore[reportReturnType]  # slot holds M: Bus checks the type


@final
class _StateWriter[M: Message](AbstractStateWriter[M]):
    __slots__ = ("_slot",)

    def __init__(self, slot: list[Stored[Message]]) -> None:
        self._slot = slot

    @override
    def write(self, t_ns: int, value: M) -> None:
        seq = self._slot[0].seq + 1 if self._slot else 1
        self._slot[:] = [Stored(value.copy(), t_ns, seq)]


@final
class _EventReader(AbstractEventReader):
    __slots__ = ("_pending",)

    def __init__(self, pending: set[int]) -> None:
        self._pending = pending

    @override
    def take(self) -> frozenset[int]:
        out = frozenset(self._pending)
        self._pending.clear()
        return out


@final
class _EventWriter(AbstractEventWriter):
    __slots__ = ("_sets",)

    def __init__(self, sets: list[set[int]]) -> None:
        self._sets = sets

    @override
    def write(self, t_ns: int, ids: frozenset[int]) -> None:
        for s in self._sets:
            s.update(ids)


@final
class _Server[Q: Message, R: Message](AbstractServer[Q, R]):
    __slots__ = ("_channel", "_open")

    def __init__(self, channel: _RequestChannel) -> None:
        self._channel = channel
        self._open: set[RequestId] = set()

    @override
    def take(self) -> tuple[Incoming[Q], ...]:
        out: list[Incoming[Q]] = sorted(self._channel.requests, key=lambda r: r.id)
        self._channel.requests.clear()
        self._open = {r.id for r in out}
        return tuple(out)

    @override
    def reply(self, t_ns: int, to: RequestId, response: R) -> None:
        if to not in self._open:
            raise ValueError(f"reply to {to}: no such open request")
        self._open.discard(to)
        self._channel.replies.setdefault(to.client, []).append(Response(to.seq, response.copy()))


@final
class _Client[Q: Message, R: Message](AbstractClient[Q, R]):
    __slots__ = ("_channel", "_name")

    def __init__(self, channel: _RequestChannel, name: str) -> None:
        self._channel = channel
        self._name = name
        _ = channel.replies.setdefault(name, [])

    @override
    def send(self, t_ns: int, seq: int, request: Q) -> None:
        self._channel.requests.append(Incoming(RequestId(self._name, seq), request.copy()))

    @override
    def take(self) -> tuple[Response[R], ...]:
        mine = self._channel.replies[self._name]
        out: list[Response[R]] = sorted(mine, key=lambda r: r.seq)
        mine.clear()
        return tuple(out)


@final
class MemoryTransport(AbstractTransport):
    """One node's endpoints on a Bus. Every write copies, so a node never shares a value with another."""

    __slots__ = ("_bus", "_name")

    def __init__(self, bus: Bus, node_name: str) -> None:
        self._bus = bus
        self._name = node_name

    @override
    def stream_reader[M: Message](self, service: str, type_: type[M], depth: int) -> AbstractStreamReader[M]:
        queue: deque[Message] = deque(maxlen=depth)
        self._bus.stream_queues(service, type_).append(queue)
        return _StreamReader(queue)  # pyright: ignore[reportReturnType]  # the queue holds M: Bus checks the type

    @override
    def stream_writer[M: Message](self, service: str, type_: type[M]) -> AbstractStreamWriter[M]:
        return _StreamWriter(self._bus.stream_queues(service, type_))

    @override
    def state_reader[M: Message](self, service: str, type_: type[M]) -> AbstractStateReader[M]:
        return _StateReader(self._bus.state_slot(service, type_))

    @override
    def state_writer[M: Message](self, service: str, type_: type[M]) -> AbstractStateWriter[M]:
        return _StateWriter(self._bus.state_slot(service, type_))

    @override
    def event_reader(self, service: str) -> AbstractEventReader:
        pending: set[int] = set()
        self._bus.event_sets(service).append(pending)
        return _EventReader(pending)

    @override
    def event_writer(self, service: str) -> AbstractEventWriter:
        return _EventWriter(self._bus.event_sets(service))

    @override
    def server[Q: Message, R: Message](self, service: str, request: type[Q], reply: type[R]) -> AbstractServer[Q, R]:
        return _Server(self._bus.request_channel(service, request, reply))

    @override
    def client[Q: Message, R: Message](self, service: str, request: type[Q], reply: type[R]) -> AbstractClient[Q, R]:
        return _Client(self._bus.request_channel(service, request, reply), self._name)
