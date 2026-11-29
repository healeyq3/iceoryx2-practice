"""The abstract/final pattern holds for every interface implementation."""

import os

import iceoryx2 as iox2
import pytest

from larry.core.abstract import Module
from larry.core.clock import AbstractClock, ManualClock, MonotonicClock
from larry.system.graph import EventService, Graph, RequestService, StateService, StreamService
from larry.messages import Alarm, CommandVerdict, Distance, OperatorCommand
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
)
from larry.runtime.transports.iox import IoxServices, IoxTransport
from larry.runtime.transports.memory import Bus


def transports() -> list[AbstractTransport]:
    graph = Graph(
        {"s0": StreamService(Distance), "v0": StateService(Distance), "e0": EventService(Alarm), "r0": RequestService(OperatorCommand, CommandVerdict)},
        (),
    )
    prefix = f"larry-abstract/{os.getpid()}"
    _SERVICES.append(IoxServices(graph, prefix, iox2.ServiceType.Local))
    return [Bus().transport("t"), IoxTransport("t", prefix, iox2.ServiceType.Local)]


_SERVICES: list[IoxServices] = []  # keeps the iceoryx2 services alive for the whole module


def implementations() -> list[tuple[object, type]]:
    out: list[tuple[object, type]] = [(MonotonicClock(), AbstractClock), (ManualClock(), AbstractClock)]
    for tr in transports():
        out += [
            (tr, AbstractTransport),
            (tr.stream_reader("s0", Distance, 1), AbstractStreamReader),
            (tr.stream_writer("s0", Distance), AbstractStreamWriter),
            (tr.state_reader("v0", Distance), AbstractStateReader),
            (tr.state_writer("v0", Distance), AbstractStateWriter),
            (tr.event_reader("e0"), AbstractEventReader),
            (tr.event_writer("e0"), AbstractEventWriter),
            (tr.server("r0", OperatorCommand, CommandVerdict), AbstractServer),
            (tr.client("r0", OperatorCommand, CommandVerdict), AbstractClient),
        ]
    return out


@pytest.mark.parametrize("obj,interface", implementations(), ids=lambda x: type(x).__qualname__ if not isinstance(x, type) else x.__name__)
def test_implementation_is_final_slotted_and_nominal(obj: object, interface: type) -> None:
    cls = type(obj)
    assert isinstance(obj, interface) and isinstance(obj, Module)  # nominal: declared, not just shaped
    assert getattr(cls, "__final__", False), f"{cls.__qualname__} is not @final"
    assert "__dict__" not in dir(obj), f"{cls.__qualname__} has no __slots__"


def test_interfaces_cannot_be_instantiated() -> None:
    def make(interface: type[Module]) -> Module:
        return interface()  # pyright: ignore[reportAbstractUsage]  # the test: it must raise

    for interface in (AbstractClock, AbstractTransport, AbstractStreamReader, AbstractEventWriter, AbstractServer):
        with pytest.raises(TypeError, match="abstract"):
            _ = make(interface)
