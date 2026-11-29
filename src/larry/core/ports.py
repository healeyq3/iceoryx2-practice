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
| Stream  | StreamIn[M]      -> tuple[M, ...]              | StreamOut[M]     -> tuple[M, ...]      |
| State   | StateIn[M]       -> Latest[M]                  | StateOut[M]      -> M | None           |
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
  the step that receives it; the reply goes to that client only. Requests do
  not build up at the server: an unanswered request is a contract error
  (larry.runtime.runner). Between two server steps, requests wait in the
  transport. A client gets no timeout: it declares a timer if it needs one.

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
class Latest[M: Message]:
    """What a State input field holds: the service's latest value, its write time, and `changed`.

    The runner (larry.runtime.runner) builds one per State input on each step.
    A State keeps only its last write, so a reader sees the latest value even if
    it started after the write.
    `value` and `t` are None together, and only before the first write to the
    service. This happens at `Start` (the writer has not stepped yet), and on an
    `external` service before its driver writes. Handle None in the node.
    """

    value: M | None
    """The latest value written (None: never written)."""
    t: Time | None
    """Write time of `value`: the writer's step time (None: never written)."""
    changed: bool
    """True if written since this node's previous step.

    The transport counts the writes to each State. The runner compares that
    count with the count at this reader's previous step. So the first read after
    any write is True, also if the value is equal to the old one. Never written: False.
    """


@final
@dataclass(frozen=True, slots=True, order=True)
class RequestId:
    """Which request a reply answers. Deterministic: the client's name and its sequence number.

    The transport builds it when the server takes a request. No random or
    transport-specific id is used, so replay sees the same ids as the run.
    """

    client: str
    """The client node's instance name."""
    seq: int
    """The client's `Outgoing.seq` for this request."""


@final
@dataclass(frozen=True, slots=True)
class Incoming[Q: Message]:
    """A request, as the server sees it: one element of a RequestIn field.

    The server's transport endpoint creates it. The server copies `id` into the
    `Reply.to` of its answer, in the same step.
    """

    id: RequestId
    request: Q


@final
@dataclass(frozen=True, slots=True)
class Reply[R: Message]:
    """The server's answer to one request: one element of a ReplyOut field.

    The server node creates it. `to` is the `id` of an `Incoming` of this step.
    The runner sends it to that client only, and rejects a reply to any other id.
    """

    to: RequestId
    response: R


@final
@dataclass(frozen=True, slots=True)
class Outgoing[Q: Message]:
    """A request, as the client sends it: one element of a RequestOut field.

    The client node creates it and picks `seq`. `seq` must increase from one
    request to the next on that port (the runner checks this; start at 1).
    The client does not name itself: the runner adds its instance name, which
    makes the server's `RequestId`.
    """

    seq: int
    request: Q


@final
@dataclass(frozen=True, slots=True)
class Response[R: Message]:
    """A reply, as the client sees it: one element of a ReplyIn field.

    The client's transport endpoint creates it. `seq` is the `Outgoing.seq` of
    the request it answers, so the client can match them.
    The server answers in the step that receives the request. Until that step,
    the request is pending; there is no timeout.
    """

    seq: int
    response: R


# --- port specs ------------------------------------------------------------------------
# A spec is the metadata in a field's `Annotated[...]`. It names the port's kind
# and message type. The graph (larry.system.graph) matches it to a service, and
# the runner picks a transport endpoint from it.


@final
@dataclass(frozen=True, slots=True)
class StreamIn[M: Message]:
    """Reads a Stream. Field type `tuple[M, ...]`: the messages since the last step, oldest first."""

    type: type[M]
    depth: int = 8
    """At most this many messages per step; older ones are dropped. Sizes the subscriber buffer."""

    def __post_init__(self) -> None:
        if not 1 <= self.depth <= MAX_DEPTH:
            raise ValueError(f"depth must be in [1, {MAX_DEPTH}], got {self.depth}")


@final
@dataclass(frozen=True, slots=True)
class StreamOut[M: Message]:
    """Writes a Stream. Field type `tuple[M, ...]`: the messages of this step (empty: no write)."""

    type: type[M]


@final
@dataclass(frozen=True, slots=True)
class StateIn[M: Message]:
    """Reads a State. Field type `Latest[M]`."""

    type: type[M]


@final
@dataclass(frozen=True, slots=True)
class StateOut[M: Message]:
    """Writes a State. Field type `M | None`.

    None means "no write in this step": the service keeps its last value, and
    no reader's OnWrite fires. So a node can write only on change. This saves
    work downstream and breaks zero-delay loops (docs/lockstep.md §5).
    """

    type: type[M]


@final
@dataclass(frozen=True, slots=True)
class EventIn[E: IntEnum]:
    """Reads an Event. Field type `frozenset[E]`: the ids raised since the last step."""

    type: type[E]


@final
@dataclass(frozen=True, slots=True)
class EventOut[E: IntEnum]:
    """Raises an Event. Field type `frozenset[E]` (empty: no write)."""

    type: type[E]


@final
@dataclass(frozen=True, slots=True)
class RequestIn[Q: Message, R: Message]:
    """Server side: the requests. Field type `tuple[Incoming[Q], ...]`.

    Pair it with a ReplyOut on the same service (the graph checks this).
    """

    request: type[Q]
    reply: type[R]


@final
@dataclass(frozen=True, slots=True)
class ReplyOut[R: Message]:
    """Server side: the replies. Field type `tuple[Reply[R], ...]`: one per Incoming of this step."""

    type: type[R]


@final
@dataclass(frozen=True, slots=True)
class RequestOut[Q: Message, R: Message]:
    """Client side: the requests. Field type `tuple[Outgoing[Q], ...]`.

    Pair it with a ReplyIn on the same service (the graph checks this).
    """

    request: type[Q]
    reply: type[R]


@final
@dataclass(frozen=True, slots=True)
class ReplyIn[R: Message]:
    """Client side: the replies to this client's requests. Field type `tuple[Response[R], ...]`, sorted by seq."""

    type: type[R]


@final
@dataclass(frozen=True, slots=True)
class WakeAt:
    """Marks the Outputs field that holds the node's wake-up request. Not a port.

    Field type `Time | None`. A time w asks for one step at w, with cause `Woke`
    (larry.core.triggers). None asks for nothing. Each step replaces the previous
    request, so None also cancels it. w must be after the step time (the runner checks this).
    No data moves and no service is wired. The runner reads the field after
    `step` and reports it in its `Commit`. The owner of time (the sim conductor
    or the real-time loop) gives it to `Schedule.wake_at`.
    It is declared here because it is an Outputs field, read off the Outputs
    dataclass like the ports.
    """


# The spec unions: what `input_ports` and `output_ports` return.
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
    """Field name (= port name) -> spec. WakeAt is not in it."""
    wake_at: str | None
    """The name of the WakeAt field, if any (outputs only)."""


def _declared(cls: type[object], kinds: tuple[type[object], ...]) -> Declared:
    """Read the port spec of every field of `cls`; raise TypeError on a malformed field."""
    if not dataclasses.is_dataclass(cls):
        raise TypeError(f"{cls.__name__} must be a dataclass")
    hints = get_type_hints(cls, include_extras=True)
    ports: dict[str, InSpec | OutSpec] = {}
    wake_at: str | None = None
    for f in dataclasses.fields(cls):
        hint: object = hints[f.name]
        if get_origin(hint) is not Annotated:
            raise TypeError(f"{cls.__name__}.{f.name}: needs a port annotation, e.g. Annotated[..., StreamIn(M)]")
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
    """Raise TypeError if the field type `base` does not fit `spec` (see `_SHAPE`)."""
    want = _SHAPE[type(spec)]
    origin = get_origin(base)
    if want == "optional":
        ok = type(None) in get_args(base)
    else:
        ok = origin is want or base is want
    if not ok:
        raise TypeError(f"{where}: {type(spec).__name__} needs a field of type {want if want != 'optional' else 'X | None'}, got {base}")


def input_ports(cls: type[object]) -> dict[str, InSpec]:
    """Field name -> input spec, from a node's Inputs dataclass.

    Called when a node class is defined (larry.core.node), by the graph
    (larry.system.graph) and by the runner. Raises TypeError if a field is malformed.
    """
    return {name: spec for name, spec in _declared(cls, _IN_SPECS).ports.items() if isinstance(spec, _IN_SPECS)}


def output_ports(cls: type[object]) -> dict[str, OutSpec]:
    """Field name -> output spec, from a node's Outputs dataclass (WakeAt excluded).

    Raises TypeError if a field is malformed.
    """
    return {name: spec for name, spec in _declared(cls, _OUT_SPECS).ports.items() if isinstance(spec, _OUT_SPECS[:-1])}


def wake_at_field(cls: type[object]) -> str | None:
    """The name of the Outputs field marked WakeAt(), if any."""
    return _declared(cls, _OUT_SPECS).wake_at
