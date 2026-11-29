"""Ports: what a node exchanges (data flow), independent of any transport.

A node declares its ports as `Annotated` fields on its Inputs and Outputs
dataclasses. The field name is the port name. The annotation gives both the
Python type the step function sees and the port spec the NodeRunner needs:

    @final
    @dataclass(frozen=True, slots=True)
    class Inputs:
        distance: Annotated[tuple[Distance, ...], StreamIn(Distance, depth=3)]
        mission: Annotated[Latest[Mission], StateIn(Mission)]

Four kinds (docs/architecture.md §2). "Since its last step" means: written at
an earlier instant, or earlier in the same instant (an earlier wave), and not
yet seen by this node.

| Kind    | Input spec -> field type                       | Output spec -> field type              |
|---------|------------------------------------------------|----------------------------------------|
| Stream  | StreamIn[T]      -> tuple[T, ...]              | StreamOut[T]     -> tuple[T, ...]      |
| State   | StateIn[T]       -> Latest[T]                  | StateOut[T]      -> T | None           |
| Event   | EventIn[E]       -> frozenset[E]               | EventOut[E]      -> frozenset[E]       |
| Request | server: RequestIn[Q, R] -> tuple[Incoming[Q], ...] | server: ReplyOut[R] -> tuple[Reply[R], ...] |
|         | client: ReplyIn[R] -> tuple[Response[R], ...]  | client: RequestOut[Q] -> tuple[Outgoing[Q], ...] |

And one output that is not a port: `WakeAt() -> Time | None`, the node's
request to be woken (larry.core.triggers).

Semantics every transport provides:
- Stream: every message, in order. A reader gets the messages written since
  its last step, at most `depth` (the oldest are dropped). One writer.
- State: the latest value and its write time; `changed` if written since the
  reader's last step. A late reader sees the value at once. One writer.
- Event: the set of ids written since the reader's last step. Repeats
  collapse; there is no order and no payload. Any number of writers.
- Request: a client sends requests; the one server answers each request in
  the step that receives it; the reply goes to that client only.

Nodes never name services: the graph (larry.system.graph) wires ports to services.
"""

import dataclasses
from dataclasses import dataclass
from enum import IntEnum
from typing import Annotated, Any, Final, final, get_args, get_origin, get_type_hints

from larry.core.clock import Time
from larry.core.message import Message

MAX_DEPTH: Final = 64
"""Upper bound on StreamIn.depth (transports size their buffers with it)."""


# --- values a node sees ------------------------------------------------------------


@final
@dataclass(frozen=True, slots=True)
class Latest[T]:
    """A State input: the latest value, or None if it was never written."""

    value: T | None
    t: Time | None
    """Write time of `value` (None: never written)."""
    changed: bool
    """True if written since this node's previous step."""


@final
@dataclass(frozen=True, slots=True, order=True)
class RequestId:
    """Which request a reply answers. Deterministic: the client's name and its sequence number."""

    client: str
    seq: int


@final
@dataclass(frozen=True, slots=True)
class Incoming[Q]:
    """A request, as the server sees it."""

    id: RequestId
    request: Q


@final
@dataclass(frozen=True, slots=True)
class Reply[R]:
    """The server's answer to one request."""

    to: RequestId
    response: R


@final
@dataclass(frozen=True, slots=True)
class Outgoing[Q]:
    """A request, as the client sends it. `seq` must increase from one request to the next."""

    seq: int
    request: Q


@final
@dataclass(frozen=True, slots=True)
class Response[R]:
    """A reply, as the client sees it: `seq` is the request's."""

    seq: int
    response: R


# --- port specs ------------------------------------------------------------------------


@final
@dataclass(frozen=True, slots=True)
class StreamIn[T: Message]:
    type: type[T]
    depth: int = 8

    def __post_init__(self) -> None:
        if not 1 <= self.depth <= MAX_DEPTH:
            raise ValueError(f"depth must be in [1, {MAX_DEPTH}], got {self.depth}")


@final
@dataclass(frozen=True, slots=True)
class StreamOut[T: Message]:
    type: type[T]


@final
@dataclass(frozen=True, slots=True)
class StateIn[T: Message]:
    type: type[T]


@final
@dataclass(frozen=True, slots=True)
class StateOut[T: Message]:
    type: type[T]


@final
@dataclass(frozen=True, slots=True)
class EventIn[E: IntEnum]:
    type: type[E]


@final
@dataclass(frozen=True, slots=True)
class EventOut[E: IntEnum]:
    type: type[E]


@final
@dataclass(frozen=True, slots=True)
class RequestIn[Q: Message, R: Message]:
    """Server side: the requests. Pair it with a ReplyOut on the same service."""

    request: type[Q]
    reply: type[R]


@final
@dataclass(frozen=True, slots=True)
class ReplyOut[R: Message]:
    """Server side: the replies."""

    type: type[R]


@final
@dataclass(frozen=True, slots=True)
class RequestOut[Q: Message, R: Message]:
    """Client side: the requests. Pair it with a ReplyIn on the same service."""

    request: type[Q]
    reply: type[R]


@final
@dataclass(frozen=True, slots=True)
class ReplyIn[R: Message]:
    """Client side: the replies to this client's requests."""

    type: type[R]


@final
@dataclass(frozen=True, slots=True)
class WakeAt:
    """Not a port: the output field holds the time the node wants to be woken (or None)."""


type InSpec = StreamIn[Any] | StateIn[Any] | EventIn[Any] | RequestIn[Any, Any] | ReplyIn[Any]
type OutSpec = StreamOut[Any] | StateOut[Any] | EventOut[Any] | ReplyOut[Any] | RequestOut[Any, Any]

_IN_SPECS = (StreamIn, StateIn, EventIn, RequestIn, ReplyIn)
_OUT_SPECS = (StreamOut, StateOut, EventOut, ReplyOut, RequestOut, WakeAt)

# The field type each spec requires (checked when a node class is defined).
_SHAPE: dict[type, object] = {
    StreamIn: tuple,
    StreamOut: tuple,
    StateIn: Latest,
    StateOut: "optional",
    EventIn: frozenset,
    EventOut: frozenset,
    RequestIn: tuple,
    ReplyOut: tuple,
    RequestOut: tuple,
    ReplyIn: tuple,
    WakeAt: "optional",
}


# --- reading declarations off a dataclass --------------------------------------------


@final
@dataclass(frozen=True, slots=True)
class Declared:
    """The ports of one Inputs or Outputs dataclass."""

    ports: dict[str, InSpec | OutSpec]
    wake_at: str | None
    """The name of the WakeAt field, if any (outputs only)."""


def _declared(cls: type[object], kinds: tuple[type[object], ...]) -> Declared:
    if not dataclasses.is_dataclass(cls):
        raise TypeError(f"{cls.__name__} must be a dataclass")
    hints = get_type_hints(cls, include_extras=True)
    ports: dict[str, InSpec | OutSpec] = {}
    wake_at: str | None = None
    for f in dataclasses.fields(cls):
        hint: object = hints[f.name]
        if get_origin(hint) is not Annotated:
            raise TypeError(f"{cls.__name__}.{f.name}: needs a port annotation, e.g. Annotated[..., StreamIn(T)]")
        base, *extras = get_args(hint)
        specs: list[object] = [m for m in extras if isinstance(m, kinds)]
        if len(specs) != 1:
            raise TypeError(f"{cls.__name__}.{f.name}: needs exactly one port annotation of {[k.__name__ for k in kinds]}")
        spec = specs[0]
        _check_shape(f"{cls.__name__}.{f.name}", base, spec)
        if isinstance(spec, WakeAt):
            if wake_at is not None:
                raise TypeError(f"{cls.__name__}: at most one WakeAt field")
            wake_at = f.name
        else:
            ports[f.name] = spec  # pyright: ignore[reportArgumentType]  # filtered by `kinds` above
    return Declared(ports, wake_at)


def _check_shape(where: str, base: object, spec: object) -> None:
    want = _SHAPE[type(spec)]
    origin = get_origin(base)
    if want == "optional":
        ok = type(None) in get_args(base)
    else:
        ok = origin is want or base is want
    if not ok:
        raise TypeError(f"{where}: {type(spec).__name__} needs a field of type {want if want != 'optional' else 'X | None'}, got {base}")


def input_ports(cls: type[object]) -> dict[str, InSpec]:
    """Field name -> input spec, from a node's Inputs dataclass."""
    return {name: spec for name, spec in _declared(cls, _IN_SPECS).ports.items() if isinstance(spec, _IN_SPECS)}


def output_ports(cls: type[object]) -> dict[str, OutSpec]:
    """Field name -> output spec, from a node's Outputs dataclass (WakeAt excluded)."""
    return {name: spec for name, spec in _declared(cls, _OUT_SPECS).ports.items() if isinstance(spec, _OUT_SPECS[:-1])}


def wake_at_field(cls: type[object]) -> str | None:
    """The name of the Outputs field marked WakeAt(), if any."""
    return _declared(cls, _OUT_SPECS).wake_at
