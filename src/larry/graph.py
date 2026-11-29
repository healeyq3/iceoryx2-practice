"""The graph: which services exist, and which node port connects to which service.

Wiring lives here, in one place, not in the nodes. A node declares port names,
kinds and types (larry.ports); an `Instance` adds the wiring port -> service;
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
- instance names are unique.

`fanout` answers the conductor's question "this port was written; whose input
does that trigger?" (larry.sim). It is derived from the wiring only.
"""

from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from enum import IntEnum
from functools import cached_property
from typing import Any, final

from larry.message import Message
from larry.node import AbstractNode
from larry.ports import (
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
    type: type[Message]
    external: bool = False
    """Written outside the graph (a driver or link adapter on the vehicle): no writer needed."""


@final
@dataclass(frozen=True, slots=True)
class StateService:
    type: type[Message]
    external: bool = False


@final
@dataclass(frozen=True, slots=True)
class EventService:
    type: type[IntEnum]


@final
@dataclass(frozen=True, slots=True)
class RequestService:
    request: type[Message]
    reply: type[Message]


type Service = StreamService | StateService | EventService | RequestService


class GraphError(ValueError):
    pass


# --- instances --------------------------------------------------------------------------


@final
@dataclass(frozen=True)
class Instance:
    """A node plus its wiring (port name -> service name)."""

    node: AbstractNode[Any, Any, Any]
    wiring: Mapping[str, str] = field(default_factory=dict[str, str])

    @property
    def name(self) -> str:
        return self.node.name

    @cached_property
    def inputs(self) -> dict[str, InSpec]:
        return input_ports(self.node.inputs)

    @cached_property
    def outputs(self) -> dict[str, OutSpec]:
        return output_ports(self.node.outputs)

    def service(self, port: str) -> str:
        if port not in self.wiring:
            raise GraphError(f"{self.name}.{port}: port is not wired")
        return self.wiring[port]


@final
@dataclass(frozen=True, slots=True)
class Target:
    """An input that a write reaches."""

    instance: str
    port: str
    only_requester: bool = False
    """A reply reaches only the client that sent the request."""


def _matches(spec: InSpec | OutSpec, service: Service) -> bool:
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
    services: Mapping[str, Service]
    instances: tuple[Instance, ...]

    def __post_init__(self) -> None:
        self._check()

    def instance(self, name: str) -> Instance:
        for inst in self.instances:
            if inst.name == name:
                return inst
        raise KeyError(f"no instance {name!r}; have {[i.name for i in self.instances]}")

    def replace(self, name: str, by: Instance) -> "Graph":
        _ = self.instance(name)  # must exist
        return Graph(self.services, tuple(by if i.name == name else i for i in self.instances))

    def without(self, names: Iterable[str]) -> "Graph":
        drop = set(names)
        return Graph(self.services, tuple(i for i in self.instances if i.name not in drop))

    @cached_property
    def fanout(self) -> dict[tuple[str, str], tuple[Target, ...]]:
        """(writer instance, output port) -> the inputs that the write reaches."""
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
        names = [i.name for i in self.instances]
        if dupes := sorted({n for n in names if names.count(n) > 1}):
            raise GraphError(f"duplicate instance names: {dupes}")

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
    match x:
        case RequestIn() | RequestOut() | RequestService():
            return f"{type(x).__name__}[{x.request.__name__}, {x.reply.__name__}]"
        case _:
            return f"{type(x).__name__}[{x.type.__name__}]"
