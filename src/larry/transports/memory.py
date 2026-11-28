"""In-memory transport: one process, plain Python containers.

The reference implementation of larry.ports semantics. It has no timing of its
own, so with a ManualClock everything is deterministic. Tests use it, and it
keeps the port abstraction honest: anything that only works on iceoryx2 shows
up as a difference between the two transports.
"""

from collections import defaultdict, deque
from typing import Any

from larry.messages import Message
from larry.ports import EventIn, EventOut, StreamIn, StreamOut


class Bus:
    """Shared by all in-memory transports that should see each other."""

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


class _StreamReader[T: Message]:
    def __init__(self, queue: deque[T]) -> None:
        self._queue = queue

    def take(self) -> tuple[T, ...]:
        out = tuple(self._queue)
        self._queue.clear()
        return out


class _StreamWriter[T: Message]:
    def __init__(self, queues: list[deque[Message]]) -> None:
        self._queues = queues  # live list: readers that join later get added

    def write(self, msg: T) -> None:
        for q in self._queues:
            q.append(msg.copy())  # deque(maxlen) drops the oldest when full


class _EventReader:
    def __init__(self, pending: set[int]) -> None:
        self._pending = pending

    def take(self) -> tuple[int, ...]:
        out = tuple(sorted(self._pending))
        self._pending.clear()
        return out


class _EventWriter:
    def __init__(self, sets: list[set[int]]) -> None:
        self._sets = sets

    def write(self, event_id: int) -> None:
        for s in self._sets:
            s.add(event_id)


class MemoryTransport:
    def __init__(self, bus: Bus, node_name: str) -> None:
        self._bus = bus
        self.node_name = node_name

    def stream_reader[T: Message](self, port: StreamIn[T]) -> _StreamReader[T]:
        queue: deque[Message] = deque(maxlen=port.depth)
        self._bus.stream_queues(port.service, port.type).append(queue)
        return _StreamReader(queue)  # pyright: ignore[reportReturnType]  # queue holds T by the type check above

    def stream_writer[T: Message](self, port: StreamOut[T]) -> _StreamWriter[T]:
        return _StreamWriter(self._bus.stream_queues(port.service, port.type))

    def event_reader(self, port: EventIn[Any]) -> _EventReader:
        pending: set[int] = set()
        self._bus.event_sets(port.service).append(pending)
        return _EventReader(pending)

    def event_writer(self, port: EventOut[Any]) -> _EventWriter:
        return _EventWriter(self._bus.event_sets(port.service))
