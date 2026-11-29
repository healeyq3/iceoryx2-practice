"""The abstract/final pattern holds for every interface implementation."""

import pytest

from larry.abstract import Module
from larry.clock import AbstractClock, ManualClock, MonotonicClock
from larry.messages import CommandVerdict, Distance, OperatorCommand
from larry.transport import (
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
from larry.transports.memory import Bus


def transports() -> list[AbstractTransport]:
    return [Bus().transport("t")]


def implementations() -> list[tuple[object, type]]:
    out: list[tuple[object, type]] = [(MonotonicClock(), AbstractClock), (ManualClock(), AbstractClock)]
    for i, tr in enumerate(transports()):
        out += [
            (tr, AbstractTransport),
            (tr.stream_reader(f"s{i}", Distance, 4), AbstractStreamReader),
            (tr.stream_writer(f"s{i}", Distance), AbstractStreamWriter),
            (tr.state_reader(f"v{i}", Distance), AbstractStateReader),
            (tr.state_writer(f"v{i}", Distance), AbstractStateWriter),
            (tr.event_reader(f"e{i}"), AbstractEventReader),
            (tr.event_writer(f"e{i}"), AbstractEventWriter),
            (tr.server(f"r{i}", OperatorCommand, CommandVerdict), AbstractServer),
            (tr.client(f"r{i}", OperatorCommand, CommandVerdict), AbstractClient),
        ]
    return out


@pytest.mark.parametrize("obj,interface", implementations(), ids=lambda x: type(x).__qualname__ if not isinstance(x, type) else x.__name__)
def test_implementation_is_final_slotted_and_nominal(obj: object, interface: type) -> None:
    cls = type(obj)
    assert isinstance(obj, interface) and isinstance(obj, Module)  # nominal: declared, not just shaped
    assert getattr(cls, "__final__", False), f"{cls.__qualname__} is not @final"
    assert "__dict__" not in dir(obj), f"{cls.__qualname__} has no __slots__"


def test_interfaces_cannot_be_instantiated() -> None:
    for interface in (AbstractClock, AbstractTransport, AbstractStreamReader, AbstractEventWriter, AbstractServer):
        with pytest.raises(TypeError, match="abstract"):
            _ = interface()  # pyright: ignore[reportAbstractUsage]
