"""The abstract/final pattern holds for every interface implementation."""


import iceoryx2 as iox2
import pytest

from larry.abstract import Module
from larry.clock import AbstractClock, ManualClock, MonotonicClock
from larry.messages import Distance, DistanceEvent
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
from larry.transports.iox import IoxTransport
from larry.transports.memory import Bus
from larry.transports.zeromq import Network


def transports() -> list[AbstractTransport]:
    return [Bus().transport("t"), IoxTransport("abstract_probe", iox2.ServiceType.Local), Network().transport("t")]


def implementations() -> list[tuple[object, type]]:
    out: list[tuple[object, type]] = [(MonotonicClock(), AbstractClock), (ManualClock(), AbstractClock)]
    for i, tr in enumerate(transports()):
        out += [
            (tr, AbstractTransport),
            (tr.stream_reader(StreamIn(Distance, service=f"a{i}")), AbstractStreamReader),
            (tr.stream_writer(StreamOut(Distance, service=f"a{i}")), AbstractStreamWriter),
            (tr.event_reader(EventIn(DistanceEvent, service=f"e{i}")), AbstractEventReader),
            (tr.event_writer(EventOut(DistanceEvent, service=f"e{i}")), AbstractEventWriter),
        ]
    return out


@pytest.mark.parametrize("obj,interface", implementations(), ids=lambda x: type(x).__qualname__ if not isinstance(x, type) else x.__name__)
def test_implementation_is_final_slotted_and_nominal(obj: object, interface: type) -> None:
    cls = type(obj)
    assert isinstance(obj, interface) and isinstance(obj, Module)  # nominal: declared, not just shaped
    assert getattr(cls, "__final__", False), f"{cls.__qualname__} is not @final"
    assert not hasattr(obj, "__dict__"), f"{cls.__qualname__} has no __slots__"


def test_interfaces_cannot_be_instantiated() -> None:
    for interface in (AbstractClock, AbstractTransport, AbstractStreamReader, AbstractEventWriter):
        with pytest.raises(TypeError, match="abstract"):
            interface()  # pyright: ignore[reportAbstractUsage]


