"""Graph checks and fan-out (larry.system.graph), and port declaration checks (larry.core.ports)."""

from dataclasses import dataclass
from typing import Annotated, final, override

import pytest
from toys import AlarmLog, Brake, Client, Nothing, Phases, Raiser, Sensor, Server, Watch, WatchIn

from larry.system.graph import EventService, Graph, GraphError, Instance, RequestService, StateService, StreamService, Target
from larry.messages import Alarm, BrakeCommand, CommandVerdict, Distance, Mission, OperatorCommand
from larry.core.node import AbstractNode
from larry.core.ports import StateIn, StreamIn, input_ports
from larry.core.triggers import Activation, OnWrite, Triggers

BRAKE = {"distance": "distance", "brake": "brake", "alarms": "alarms"}
SERVICES = {"distance": StreamService(Distance), "brake": StreamService(BrakeCommand), "alarms": EventService(Alarm)}


def test_fanout_follows_the_wiring() -> None:
    g = Graph(SERVICES, (Instance(Sensor(), {"distance": "distance"}), Instance(Brake(), BRAKE), Instance(AlarmLog(), {"alarms": "alarms"})))
    assert g.fanout[("sensor", "distance")] == (Target("brake", "distance"),)
    assert g.fanout[("brake", "alarms")] == (Target("alarm_log", "alarms"),)
    assert g.fanout[("brake", "brake")] == ()


def test_replies_reach_only_requesters_and_requests_only_the_server() -> None:
    w = {"commands": "c", "verdicts": "c"}
    g = Graph({"c": RequestService(OperatorCommand, CommandVerdict)}, (Instance(Client(), w), Instance(Server(), w)))
    assert g.fanout[("client", "commands")] == (Target("server", "commands"),)
    assert g.fanout[("server", "verdicts")] == (Target("client", "verdicts", only_requester=True),)


@pytest.mark.parametrize(
    "instances,match",
    [
        ((Instance(Brake(), BRAKE),), "nothing writes it"),
        ((Instance(Sensor(), {"distance": "distance"}), Instance(Sensor(name="s2"), {"distance": "distance"})), "2 writers"),
        ((Instance(Sensor(), {}),), "not wired"),
        ((Instance(Sensor(), {"distance": "nope"}),), "unknown service"),
        ((Instance(Sensor(), {"distance": "brake"}),), "does not match"),
        ((Instance(Sensor(), {"distance": "distance", "extra": "x"}),), "unknown ports"),
        ((Instance(Sensor(), {"distance": "distance"}), Instance(Sensor(), {"distance": "distance"})), "duplicate"),
    ],
)
def test_wiring_errors(instances: tuple[Instance, ...], match: str) -> None:
    with pytest.raises(GraphError, match=match):
        _ = Graph(SERVICES, instances)


def test_state_has_one_writer_events_many() -> None:
    m = {"mission": StateService(Mission)}
    with pytest.raises(GraphError, match="2 writers"):
        _ = Graph(m, (Instance(Phases(), {"mission": "mission"}), Instance(Phases(name="p2"), {"mission": "mission"})))
    _ = Graph({"alarms": EventService(Alarm)}, (Instance(Raiser(name="a"), {"alarms": "alarms"}), Instance(Raiser(name="b"), {"alarms": "alarms"})))
    _ = Graph(m, (Instance(Phases(), {"mission": "mission"}), Instance(Watch(), {"mission": "mission"})))


def test_request_ports_pair_on_one_service() -> None:
    services = {"c": RequestService(OperatorCommand, CommandVerdict), "d": RequestService(OperatorCommand, CommandVerdict)}
    with pytest.raises(GraphError, match="as a request client"):
        _ = Graph(services, (Instance(Client(), {"commands": "c", "verdicts": "d"}), Instance(Server(), {"commands": "c", "verdicts": "c"})))
    with pytest.raises(GraphError, match="no server"):
        _ = Graph(services, (Instance(Client(), {"commands": "c", "verdicts": "c"}),))


def test_port_fields_must_have_the_right_shape() -> None:
    @final
    @dataclass(frozen=True)
    class Bad:
        mission: Annotated[Mission, StateIn(Mission)]  # should be Latest[Mission]

    with pytest.raises(TypeError, match="needs a field of type"):
        _ = input_ports(Bad)

    @final
    @dataclass(frozen=True)
    class Unannotated:
        distance: tuple[Distance, ...]

    with pytest.raises(TypeError, match="needs a port annotation"):
        _ = input_ports(Unannotated)

    with pytest.raises(ValueError, match="depth"):
        _ = StreamIn(Distance, depth=0)


def test_triggers_must_name_inputs() -> None:
    @final
    @dataclass(frozen=True, slots=True)
    class Typo(AbstractNode[None, WatchIn, Nothing]):
        name: str = "typo"

        @override
        def init(self) -> None:
            return None

        @override
        def triggers(self) -> Triggers:
            return (OnWrite("misison"),)

        @override
        def step(self, state: None, _inputs: WatchIn, _act: Activation, /) -> tuple[None, Nothing]:
            return state, Nothing()

    with pytest.raises(TypeError, match="unknown input 'misison'"):
        _ = Typo()
