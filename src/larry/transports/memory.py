"""In-memory transport: one process, plain Python containers.

The reference implementation of larry.ports semantics. It has no timing of its
own, so with a ManualClock everything is deterministic. Tests use it, and it
keeps the port abstraction honest: anything that only works on iceoryx2 shows
up as a difference between the two transports.
"""

from collections import defaultdict, deque
from typing import Any, final, override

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


@final
class Bus:
    """Shared by all in-memory transports that should see each other."""

    __slots__ = ('_streams', '_stream_types', '_events')

    def __init__(self) -> None:
        self._streams: dict[str, list[deque[Message]]] = defaultdict(list)
        self._stream_types: dict[str, type[Message]] = {}
        self._events: dict[str, list[set[int]]] = defaultdict(list)

    def transport(self, node_name: str) -> "MemoryTransport":
        return MemoryTransport(self, node_name)

    def stream_queues(self, service: str, t: type[Message]) -> list[deque[Message]]:
        """The live list of reader queues for `service` (checks the payload type)."""
        known = self._stream_types.setdefault(service, t)
        if known is not t:
            raise TypeError(f"service {service!r} carries {known.__name__}, not {t.__name__}")
        return self._streams[service]

    def event_sets(self, service: str) -> list[set[int]]:
        """The live list of reader pending-sets for event `service`."""
        return self._events[service]


@final
class _StreamReader[T: Message](AbstractStreamReader[T]):
    __slots__ = ('_queue',)

    def __init__(self, queue: deque[T]) -> None:
        self._queue = queue

    @override
    def take(self) -> tuple[T, ...]:
        out = tuple(self._queue)
        self._queue.clear()
        return out


@final
class _StreamWriter[T: Message](AbstractStreamWriter[T]):
    __slots__ = ('_queues',)

    def __init__(self, queues: list[deque[Message]]) -> None:
        self._queues = queues  # live list: readers that join later get added

    @override
    def write(self, msg: T) -> None:
        for q in self._queues:
            q.append(msg.copy())  # deque(maxlen) drops the oldest when full


@final
class _EventReader(AbstractEventReader):
    __slots__ = ('_pending',)

    def __init__(self, pending: set[int]) -> None:
        self._pending = pending

    @override
    def take(self) -> tuple[int, ...]:
        out = tuple(sorted(self._pending))
        self._pending.clear()
        return out


@final
class _EventWriter(AbstractEventWriter):
    __slots__ = ('_sets',)

    def __init__(self, sets: list[set[int]]) -> None:
        self._sets = sets

    @override
    def write(self, event_id: int) -> None:
        for s in self._sets:
            s.add(event_id)


@final
class MemoryTransport(AbstractTransport):
    __slots__ = ('_bus', 'node_name')

    def __init__(self, bus: Bus, node_name: str) -> None:
        self._bus = bus
        self.node_name = node_name

    @override
    def stream_reader[T: Message](self, port: StreamIn[T]) -> _StreamReader[T]:
        queue: deque[Message] = deque(maxlen=port.depth)
        self._bus.stream_queues(port.service, port.type).append(queue)
        return _StreamReader(queue)  # pyright: ignore[reportReturnType]  # queue holds T by the type check above

    @override
    def stream_writer[T: Message](self, port: StreamOut[T]) -> _StreamWriter[T]:
        return _StreamWriter(self._bus.stream_queues(port.service, port.type))

    @override
    def event_reader(self, port: EventIn[Any]) -> _EventReader:
        pending: set[int] = set()
        self._bus.event_sets(port.service).append(pending)
        return _EventReader(pending)

    @override
    def event_writer(self, port: EventOut[Any]) -> _EventWriter:
        return _EventWriter(self._bus.event_sets(port.service))
