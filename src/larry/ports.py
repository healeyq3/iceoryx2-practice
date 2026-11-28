"""Ports: what a node needs from messaging, independent of any transport.

A node declares its ports as `Annotated` fields on its Inputs/Outputs
dataclasses. One declaration gives both the Python type (for the step function)
and the wiring (for the runner):

    @dataclass(frozen=True)
    class Inputs:
        distance: Annotated[tuple[Distance, ...], StreamIn("distance_to_obstacle", Distance)]

Semantics (every transport must provide exactly these):
- Stream: typed messages, delivered in order. A reader gets every message sent
  since its last read, up to `depth`; beyond that the oldest are dropped.
  Readers get owned copies, so nothing depends on transport buffer lifetimes.
- Event: "id happened at least once since the last read". Repeats collapse to
  one, and ids come back sorted. (This matches iceoryx2 events, which carry a
  count, not a queue.)
- No history: a reader that joins late sees only messages sent after it joined.

Request-response and shared state (blackboard) come later, when a node needs them.
"""

import dataclasses
from dataclasses import dataclass
from typing import Annotated, Any, Protocol, get_args, get_origin, get_type_hints

from larry.messages import Message

MAX_DEPTH = 64  # upper bound on StreamIn.depth (transports size buffers with it)


@dataclass(frozen=True)
class StreamIn[T: Message]:
    service: str
    type: type[T]
    depth: int = 8

    def __post_init__(self) -> None:
        if not 1 <= self.depth <= MAX_DEPTH:
            raise ValueError(f"depth must be in [1, {MAX_DEPTH}]")


@dataclass(frozen=True)
class StreamOut[T: Message]:
    service: str
    type: type[T]


@dataclass(frozen=True)
class EventIn:
    service: str


@dataclass(frozen=True)
class EventOut:
    service: str


type InPort = StreamIn[Any] | EventIn
type OutPort = StreamOut[Any] | EventOut
_IN_PORTS = (StreamIn, EventIn)
_OUT_PORTS = (StreamOut, EventOut)


# --- transport-side interfaces ------------------------------------------------


class StreamReader[T: Message](Protocol):
    def take(self) -> tuple[T, ...]:
        """All messages since the last take (oldest first), as owned copies."""
        ...


class StreamWriter[T: Message](Protocol):
    def write(self, msg: T) -> None: ...


class EventReader(Protocol):
    def take(self) -> tuple[int, ...]:
        """Distinct event ids signalled since the last take, sorted."""
        ...


class EventWriter(Protocol):
    def write(self, event_id: int) -> None: ...


class Transport(Protocol):
    """One node's connection to the messaging system."""

    def stream_reader[T: Message](self, port: StreamIn[T]) -> StreamReader[T]: ...
    def stream_writer[T: Message](self, port: StreamOut[T]) -> StreamWriter[T]: ...
    def event_reader(self, port: EventIn) -> EventReader: ...
    def event_writer(self, port: EventOut) -> EventWriter: ...


# --- reading port declarations off a dataclass -----------------------------------


def ports_of(cls: type, kinds: tuple[type, ...]) -> dict[str, Any]:
    """Map field name -> port spec, from `Annotated[..., <port>]` fields of `cls`."""
    if not dataclasses.is_dataclass(cls):
        raise TypeError(f"{cls.__name__} must be a dataclass")
    hints = get_type_hints(cls, include_extras=True)
    ports: dict[str, Any] = {}
    for f in dataclasses.fields(cls):
        hint = hints[f.name]
        specs = [m for m in get_args(hint)[1:] if isinstance(m, kinds)] if get_origin(hint) is Annotated else []
        if len(specs) != 1:
            raise TypeError(f"{cls.__name__}.{f.name}: needs exactly one port annotation of {kinds}")
        ports[f.name] = specs[0]
    return ports


def input_ports(cls: type) -> dict[str, InPort]:
    return ports_of(cls, _IN_PORTS)


def output_ports(cls: type) -> dict[str, OutPort]:
    return ports_of(cls, _OUT_PORTS)
