"""The graph: which services exist, and which node port connects to which service.

Wiring lives here, in one place, not in the nodes. A node declares port names
and types (larry.ports); an `Instance` adds the wiring port -> service; a
`Graph` checks the whole system when it is built, so a wiring mistake fails at
startup with a clear message instead of as silence at runtime.

Checks:
- every port of every instance is wired, and nothing else is;
- the service exists, and its kind (stream/event) and type match the port;
- at most one writer per service (portable: ZMQ allows one bind per endpoint);
- every read service has a writer (catches typos that would read nothing);
- instance names are unique.

`Graph.replace` swaps one instance for another (sim world or replayer in place
of a real node). The result is checked like any graph.
"""

import dataclasses
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Any

from larry.message import Message
from larry.ports import EventIn, EventOut, InPort, OutPort, Port, StreamIn, StreamOut, input_ports, output_ports
from larry.node import AbstractNode


@dataclass(frozen=True)
class Stream:
    type: type[Message]


@dataclass(frozen=True)
class Event:
    type: type[IntEnum]


type Service = Stream | Event


class GraphError(ValueError):
    pass


@dataclass(frozen=True)
class Instance:
    """A node plus its wiring. Ports are resolved: `service` is filled in."""

    node: AbstractNode[Any, Any, Any]
    wiring: Mapping[str, str] = field(default_factory=dict[str, str])

    @property
    def name(self) -> str:
        return self.node.name

    @property
    def inputs(self) -> dict[str, InPort]:
        return {n: self._resolve(n, p) for n, p in input_ports(self.node.inputs).items()}

    @property
    def outputs(self) -> dict[str, OutPort]:
        return {n: self._resolve(n, p) for n, p in output_ports(self.node.outputs).items()}

    def _resolve[P: Port](self, port_name: str, port: P) -> P:
        if port_name not in self.wiring:
            raise GraphError(f"{self.name}.{port_name}: port is not wired")
        return dataclasses.replace(port, service=self.wiring[port_name])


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
        self.instance(name)  # must exist
        return Graph(self.services, tuple(by if i.name == name else i for i in self.instances))

    def without(self, names: Iterable[str]) -> "Graph":
        drop = set(names)
        return Graph(self.services, tuple(i for i in self.instances if i.name not in drop))

    # --- validation ---

    def _check(self) -> None:
        names = [i.name for i in self.instances]
        if dupes := sorted({n for n in names if names.count(n) > 1}):
            raise GraphError(f"duplicate instance names: {dupes}")

        writers: dict[str, list[str]] = {}
        readers: dict[str, list[str]] = {}
        for inst in self.instances:
            declared = set(input_ports(inst.node.inputs)) | set(output_ports(inst.node.outputs))
            if extra := sorted(set(inst.wiring) - declared):
                raise GraphError(f"{inst.name}: wiring for unknown ports {extra}; ports are {sorted(declared)}")
            for port_name, port in [*inst.inputs.items(), *inst.outputs.items()]:
                where = f"{inst.name}.{port_name}"
                self._check_port(where, port)
                is_writer = isinstance(port, (StreamOut, EventOut))
                (writers if is_writer else readers).setdefault(port.service, []).append(where)

        for service, ws in writers.items():
            if len(ws) > 1:
                raise GraphError(f"service {service!r} has {len(ws)} writers {ws}; at most one is allowed")
        for service, rs in readers.items():
            if service not in writers:
                raise GraphError(f"service {service!r} is read by {rs} but nothing writes it")

    def _check_port(self, where: str, port: Port) -> None:
        service = self.services.get(port.service)
        if service is None:
            raise GraphError(f"{where}: unknown service {port.service!r}; known: {sorted(self.services)}")
        if isinstance(port, (StreamIn, StreamOut)):
            if not isinstance(service, Stream):
                raise GraphError(f"{where}: stream port wired to event service {port.service!r}")
        elif not isinstance(service, Event):
            raise GraphError(f"{where}: event port wired to stream service {port.service!r}")
        if port.type is not service.type:
            raise GraphError(
                f"{where}: port type {port.type.__name__} != service {port.service!r} type {service.type.__name__}"
            )
