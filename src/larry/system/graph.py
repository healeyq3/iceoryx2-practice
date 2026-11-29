"""The graph: which services exist, and which node port connects to which service.

Wiring lives here, in one place, not in the nodes. A node declares port names,
kinds and types (larry.core.ports); an `Instance` adds the wiring port -> service;
a `Graph` checks the whole system when it is built, so a wiring mistake fails
at startup with a clear message instead of as silence at runtime.

Checks:
- every port of every instance is wired, and nothing else is;
- the service exists, and its kind and type match the port;
- Stream and State: exactly one writer. Event: one or more writers.
  Request: exactly one server (RequestIn + ReplyOut on the same service);
  every client wires RequestOut + ReplyIn to the same service;
- every read service has a writer (or is `external`: written by a driver outside the graph);
- no node reads a service it writes;
- instance names are unique;
- links (`Link`): tx and rx are MavlinkFrame streams; tx has a writer in the
  graph; rx is `external`, has no writer in the graph, and one link only.

`fanout` answers the conductor's question "this port was written; whose input
does that trigger?" (larry.runtime.sim). It is derived from the wiring only.
"""

from collections.abc import Mapping
from dataclasses import dataclass, field
from enum import IntEnum
from functools import cached_property
from typing import Any, final

from larry.core.message import Message
from larry.messages import MavlinkFrame
from larry.core.node import AbstractNode
from larry.core.triggers import Triggers
from larry.core.ports import (
    EventIn,
    EventOut,
    InSpec,
    OutSpec,
    ReplyIn,
    ReplyOut,
    RequestIn,
    RequestOut,
    StateIn,
    StateOut,
    StreamIn,
    StreamOut,
    input_ports,
    output_ports,
)

# --- services --------------------------------------------------------------------------


@final
@dataclass(frozen=True, slots=True)
class StreamService:
    """A Stream service: `[services] name = { stream = "larry::T" }`."""

    type: type[Message]
    external: bool = False
    """Written outside the graph (a driver or link adapter on the vehicle): no writer needed."""


@final
@dataclass(frozen=True, slots=True)
class StateService:
    """A State service: `[services] name = { state = "larry::T" }`."""

    type: type[Message]
    external: bool = False
    """Written outside the graph (a driver or link adapter on the vehicle): no writer needed."""


@final
@dataclass(frozen=True, slots=True)
class EventService:
    """An Event service: `[services] name = { event = "larry::E" }`. `type` is the id enum."""

    type: type[IntEnum]


@final
@dataclass(frozen=True, slots=True)
class RequestService:
    """A Request service: `[services] name = { request = "larry::Q", reply = "larry::R" }`."""

    request: type[Message]
    reply: type[Message]


type Service = StreamService | StateService | EventService | RequestService
"""A service declaration. The launcher creates one iceoryx2 service per entry (larry.runtime.transports.iox)."""


class GraphError(ValueError):
    """A wiring mistake found when a `Graph` is built. The message names the instance, port, or service."""


# --- links ------------------------------------------------------------------------------


@final
@dataclass(frozen=True, slots=True)
class Link:
    """One end of a MAVLink link to another computer, over UDP: `[links.X]` in the config.

    Not a node: it does I/O, so it runs as its own process outside the graph
    (larry.runtime.udp), in real time only. It sends every frame written to `tx`
    to `peer`, and writes every frame received from `peer` to `rx`, so it is the
    one writer of `rx` (an `external` service).
    """

    name: str
    """The `[links.X]` key; it names the adapter process."""
    tx: str
    """The stream of frames to send (`larry::MavlinkFrame`; a bridge writes it)."""
    rx: str
    """The stream of frames received (`larry::MavlinkFrame`, `external`; this link writes it)."""
    bind: tuple[str, int]
    """The local UDP address (host, port) to receive on, and to send from."""
    peer: tuple[str, int]
    """The other end's UDP address (host, port). Datagrams from any other address are dropped."""


# --- instances --------------------------------------------------------------------------


@final
@dataclass(frozen=True)
class Instance:
    """One node of the system: how to make it (its type and params) plus its wiring (port name -> service name).

    The config (larry.system.config) builds one per enabled `[nodes.X]` table.
    It holds no node object: a node keeps state, so each runner and each replay
    makes its own with `make()`, and no two runs share one.
    """

    name: str
    """The instance name (the `[nodes.X]` key)."""
    node_type: type[AbstractNode[Any, Any, Any]]
    """The registered node class of the instance's `kind`."""
    params: Mapping[str, Any] = field(default_factory=dict[str, Any])
    """The checked params (larry.system.config._params): field name -> value of the node's Params."""
    wiring: Mapping[str, str] = field(default_factory=dict[str, str])

    def make(self) -> AbstractNode[Any, Any, Any]:
        """A new node, in its initial state."""
        return self.node_type(name=self.name, params=self.node_type.params_type(**self.params))

    @cached_property
    def triggers(self) -> Triggers:
        """The node's triggers (they depend on its params only), for the Schedule and the waiter."""
        return self.make().triggers()

    @cached_property
    def inputs(self) -> dict[str, InSpec]:
        """Input port name -> spec, from the node's Inputs dataclass."""
        return input_ports(self.node_type.inputs)

    @cached_property
    def outputs(self) -> dict[str, OutSpec]:
        """Output port name -> spec, from the node's Outputs dataclass (WakeAt excluded)."""
        return output_ports(self.node_type.outputs)

    def service(self, port: str) -> str:
        """The service that `port` is wired to. Raises GraphError if it is not wired."""
        if port not in self.wiring:
            raise GraphError(f"{self.name}.{port}: port is not wired")
        return self.wiring[port]


@final
@dataclass(frozen=True, slots=True)
class Target:
    """An input that a write reaches: an element of `Graph.fanout`."""

    instance: str
    port: str
    only_requester: bool = False
    """True for a ReplyIn: a reply reaches only the client that sent the request.

    The conductor then marks this target only if the commit's `replied_to` names it.
    """


def _matches(spec: InSpec | OutSpec, service: Service) -> bool:
    """True if the port spec fits the service: the same kind and the same message type(s)."""
    match spec, service:
        case (StreamIn() | StreamOut(), StreamService()):
            return spec.type is service.type
        case (StateIn() | StateOut(), StateService()):
            return spec.type is service.type
        case (EventIn() | EventOut(), EventService()):
            return spec.type is service.type
        case (RequestIn() | RequestOut(), RequestService()):
            return spec.request is service.request and spec.reply is service.reply
        case (ReplyIn() | ReplyOut(), RequestService()):
            return spec.type is service.reply
        case _:
            return False


@final
@dataclass(frozen=True)
class Graph:
    """The whole system: the services and the wired instances, checked when built.

    Built by `larry.system.config.resolve` (from TOML or an artifact) or directly
    in tests. Construction raises GraphError on any check of the module
    docstring. A Graph that exists is valid; it is read-only after that.
    The launcher sizes the services from it; the conductor uses `fanout`.
    """

    services: Mapping[str, Service]
    """Service name -> declaration."""
    instances: tuple[Instance, ...]
    links: tuple[Link, ...] = ()
    """UDP link adapters (real time only): processes outside the graph that read and write link services."""

    def __post_init__(self) -> None:
        self._check()

    def instance(self, name: str) -> Instance:
        """The instance named `name`. Raises KeyError if there is none."""
        for inst in self.instances:
            if inst.name == name:
                return inst
        raise KeyError(f"no instance {name!r}; have {[i.name for i in self.instances]}")

    @cached_property
    def fanout(self) -> dict[tuple[str, str], tuple[Target, ...]]:
        """(writer instance, output port) -> the inputs that the write reaches, sorted.

        The sim conductor (larry.runtime.sim) calls `Schedule.written` on each
        target after a commit. A RequestOut reaches only the server's RequestIn;
        a ReplyOut reaches only ReplyIn targets (each with `only_requester`).
        """
        readers: dict[str, list[Target]] = {}
        for inst in self.instances:
            for port, spec in inst.inputs.items():
                readers.setdefault(inst.service(port), []).append(Target(inst.name, port, isinstance(spec, ReplyIn)))
        out: dict[tuple[str, str], tuple[Target, ...]] = {}
        for inst in self.instances:
            for port, spec in inst.outputs.items():
                service = inst.service(port)
                reached = readers.get(service, [])
                if isinstance(spec, RequestOut):
                    reached = [r for r in reached if isinstance(self.instance(r.instance).inputs[r.port], RequestIn)]
                elif isinstance(spec, ReplyOut):
                    reached = [r for r in reached if r.only_requester]
                out[(inst.name, port)] = tuple(sorted(reached, key=lambda r: (r.instance, r.port)))
        return out

    # --- validation ---

    def _check(self) -> None:
        """Run every check of the module docstring; raise GraphError on the first failure."""
        names = [i.name for i in self.instances]
        if dupes := sorted({n for n in names if names.count(n) > 1}):
            raise GraphError(f"duplicate instance names: {dupes}")

        # Pass 1, per instance: the wiring fits the ports. Collect who writes,
        # reads and serves each service.
        writers: dict[str, list[str]] = {}
        readers: dict[str, list[str]] = {}
        servers: dict[str, list[str]] = {}
        for inst in self.instances:
            declared = set(inst.inputs) | set(inst.outputs)
            if extra := sorted(set(inst.wiring) - declared):
                raise GraphError(f"{inst.name}: wiring for unknown ports {extra}; ports are {sorted(declared)}")
            reads: set[str] = set()
            writes: set[str] = set()
            for port, spec in [*inst.inputs.items(), *inst.outputs.items()]:
                where = f"{inst.name}.{port}"
                service_name = inst.service(port)
                service = self.services.get(service_name)
                if service is None:
                    raise GraphError(f"{where}: unknown service {service_name!r}; known: {sorted(self.services)}")
                if not _matches(spec, service):
                    raise GraphError(f"{where}: {_describe(spec)} does not match service {service_name!r} ({_describe(service)})")
                match spec:
                    case RequestIn():
                        servers.setdefault(service_name, []).append(inst.name)
                    case StreamOut() | StateOut() | EventOut():
                        writers.setdefault(service_name, []).append(where)
                        writes.add(service_name)
                    case StreamIn() | StateIn() | EventIn():
                        readers.setdefault(service_name, []).append(where)
                        reads.add(service_name)
                    case ReplyOut() | RequestOut() | ReplyIn():
                        pass
            self._check_request_pairs(inst)
            if loops := sorted(reads & writes):
                raise GraphError(f"{inst.name}: reads services it writes: {loops}")

        # Pass 2, per service: writer and server counts, then the readers' writers.
        for service_name, service in self.services.items():
            ws = writers.get(service_name, [])
            if isinstance(service, (StreamService, StateService)) and len(ws) > 1:
                raise GraphError(f"service {service_name!r} has {len(ws)} writers {ws}; a {_describe(service)} has one")
            if isinstance(service, RequestService) and len(servers.get(service_name, [])) > 1:
                raise GraphError(f"service {service_name!r} has servers {servers[service_name]}; a request service has one")
        for service_name, rs in readers.items():
            service = self.services[service_name]
            external = isinstance(service, (StreamService, StateService)) and service.external
            if service_name not in writers and not external:
                raise GraphError(f"service {service_name!r} is read by {rs} but nothing writes it (external = true if a driver does)")
        for inst in self.instances:
            for port, spec in inst.outputs.items():
                if isinstance(spec, RequestOut) and inst.service(port) not in servers:
                    raise GraphError(f"{inst.name}.{port}: no server for service {inst.service(port)!r}")
        self._check_links(writers)

    def _check_links(self, writers: Mapping[str, list[str]]) -> None:
        """Each link's tx and rx are frame streams; tx has a graph writer; rx is external, unwritten, and one link's only."""
        link_names = [link.name for link in self.links]
        if dupes := sorted({n for n in link_names if link_names.count(n) > 1}):
            raise GraphError(f"duplicate link names: {dupes}")
        received: dict[str, str] = {}
        for link in self.links:
            for role, name in (("tx", link.tx), ("rx", link.rx)):
                service = self.services.get(name)
                if not (isinstance(service, StreamService) and service.type is MavlinkFrame):
                    raise GraphError(f"link {link.name}.{role}: service {name!r} must be a stream of larry::MavlinkFrame")
            if link.tx not in writers:
                raise GraphError(f"link {link.name}.tx: nothing in the graph writes {link.tx!r}")
            rx = self.services[link.rx]
            if not (isinstance(rx, StreamService) and rx.external):
                raise GraphError(f"link {link.name}.rx: service {link.rx!r} must be external (the link writes it)")
            if link.rx in writers:
                raise GraphError(f"link {link.name}.rx: {link.rx!r} is also written by {writers[link.rx]}; a stream has one writer")
            if link.rx in received:
                raise GraphError(f"link {link.name}.rx: {link.rx!r} is also written by link {received[link.rx]}")
            received[link.rx] = link.name

    @staticmethod
    def _check_request_pairs(inst: Instance) -> None:
        """A server has RequestIn + ReplyOut, a client RequestOut + ReplyIn, on one service each."""
        def services_of(kind: type, ports: Mapping[str, InSpec | OutSpec]) -> list[str]:
            return sorted(inst.service(p) for p, s in ports.items() if isinstance(s, kind))

        pairs = ((RequestIn, ReplyOut, "server"), (RequestOut, ReplyIn, "client"))
        for first, second, role in pairs:
            a = services_of(first, {**inst.inputs, **inst.outputs})
            b = services_of(second, {**inst.inputs, **inst.outputs})
            if a != b or len(set(a)) != len(a):
                raise GraphError(
                    f"{inst.name}: as a request {role}, each service needs one {first.__name__} and one "
                    f"{second.__name__}; got {first.__name__} on {a}, {second.__name__} on {b}"
                )


def _describe(x: InSpec | OutSpec | Service) -> str:
    """A short name for error messages, e.g. "StreamIn[Distance]"."""
    match x:
        case RequestIn() | RequestOut() | RequestService():
            return f"{type(x).__name__}[{x.request.__name__}, {x.reply.__name__}]"
        case _:
            return f"{type(x).__name__}[{x.type.__name__}]"
