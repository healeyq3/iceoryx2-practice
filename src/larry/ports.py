"""Ports: what a node needs from messaging, independent of any transport.

A node declares its ports as `Annotated` fields on its Inputs/Outputs
dataclasses. The field name is the port name. One declaration gives both the
Python type (for the step function) and the port spec (for the runner):

    @dataclass(frozen=True)
    class Inputs:
        distance: Annotated[tuple[Distance, ...], StreamIn(Distance, depth=3)]
        alarms: Annotated[tuple[DistanceEvent, ...], EventIn(DistanceEvent)]

Nodes do not name services. The graph (larry.graph) maps each port to a
service and fills in `service` before a transport sees the port.

Semantics (every transport must provide exactly these):
- Stream: typed messages, delivered in order. A reader gets every message sent
  since its last read, up to `depth`; beyond that the oldest are dropped.
  Readers get owned copies, so nothing depends on transport buffer lifetimes.
- Event: "id happened at least once since the last read". Repeats collapse to
  one, and ids come back sorted. (This matches iceoryx2 events, which carry a
  count, not a queue.) Ids are typed: each event service carries one IntEnum,
  as each stream carries one payload type.
- No history: a reader that joins late sees only messages sent after it joined.

Request-response and shared state (blackboard) come later, when a node needs them.
"""

import abc
import dataclasses
from dataclasses import dataclass
from enum import IntEnum
from typing import Annotated, Any, get_args, get_origin, get_type_hints

from larry.abstract import Module
from larry.message import Message

MAX_DEPTH = 64  # upper bound on StreamIn.depth (transports size buffers with it)


# `service` is empty in a node's declaration; larry.graph fills it in.


@dataclass(frozen=True)
class StreamIn[T: Message]:
    type: type[T]
    depth: int = 8
    service: str = ""

    def __post_init__(self) -> None:
        if not 1 <= self.depth <= MAX_DEPTH:
            raise ValueError(f"depth must be in [1, {MAX_DEPTH}]")


@dataclass(frozen=True)
class StreamOut[T: Message]:
    type: type[T]
    service: str = ""


@dataclass(frozen=True)
class EventIn[E: IntEnum]:
    type: type[E]
    service: str = ""


@dataclass(frozen=True)
class EventOut[E: IntEnum]:
    type: type[E]
    service: str = ""


type InPort = StreamIn[Any] | EventIn[Any]
type OutPort = StreamOut[Any] | EventOut[Any]
type Port = InPort | OutPort
_IN_PORTS = (StreamIn, EventIn)
_OUT_PORTS = (StreamOut, EventOut)


# --- transport-side interfaces ------------------------------------------------


# Abstract/final pattern (larry.abstract): each transport provides @final
# implementations of these. Only the abstract methods are overridden.


class AbstractStreamReader[T: Message](Module, abc.ABC):
    __slots__ = ()

    @abc.abstractmethod
    def take(self) -> tuple[T, ...]:
        """All messages since the last take (oldest first), as owned copies."""


class AbstractStreamWriter[T: Message](Module, abc.ABC):
    __slots__ = ()

    @abc.abstractmethod
    def write(self, msg: T) -> None: ...


class AbstractEventReader(Module, abc.ABC):
    __slots__ = ()

    @abc.abstractmethod
    def take(self) -> tuple[int, ...]:
        """Distinct event ids signalled since the last take, sorted."""


class AbstractEventWriter(Module, abc.ABC):
    __slots__ = ()

    @abc.abstractmethod
    def write(self, event_id: int) -> None: ...


class AbstractTransport(Module, abc.ABC):
    """One node's connection to the messaging system."""

    __slots__ = ()

    @abc.abstractmethod
    def stream_reader[T: Message](self, port: StreamIn[T]) -> AbstractStreamReader[T]: ...

    @abc.abstractmethod
    def stream_writer[T: Message](self, port: StreamOut[T]) -> AbstractStreamWriter[T]: ...

    @abc.abstractmethod
    def event_reader(self, port: EventIn[Any]) -> AbstractEventReader: ...

    @abc.abstractmethod
    def event_writer(self, port: EventOut[Any]) -> AbstractEventWriter: ...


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
