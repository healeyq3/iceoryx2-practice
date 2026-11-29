"""Graph checks and fan-out (larry.system.graph), and port declaration checks (larry.core.ports)."""

from dataclasses import dataclass, field
from typing import Annotated, final, override

import pytest
from toys import AlarmLog, Brake, Client, Nothing, Phases, Raiser, Sensor, Server, Watch, WatchIn, instance

from larry.system.graph import EventService, Graph, GraphError, Instance, RequestService, StateService, StreamService, Target
from larry.messages import Alarm, BrakeCommand, CommandVerdict, Distance, Mission, OperatorCommand
from larry.core.node import AbstractNode, NoParams
from larry.core.ports import StateIn, StreamIn, input_ports
from larry.core.triggers import Activation, OnWrite, Triggers

BRAKE = {"distance": "distance", "brake": "brake", "alarms": "alarms"}
SERVICES = {"distance": StreamService(Distance), "brake": StreamService(BrakeCommand), "alarms": EventService(Alarm)}


def test_fanout_follows_the_wiring() -> None:
    g = Graph(SERVICES, (instance(Sensor, {"distance": "distance"}), instance(Brake, BRAKE), instance(AlarmLog, {"alarms": "alarms"})))
    assert g.fanout[("sensor", "distance")] == (Target("brake", "distance"),)
    assert g.fanout[("brake", "alarms")] == (Target("alarm_log", "alarms"),)
    assert g.fanout[("brake", "brake")] == ()


def test_replies_reach_only_requesters_and_requests_only_the_server() -> None:
    w = {"commands": "c", "verdicts": "c"}
    g = Graph({"c": RequestService(OperatorCommand, CommandVerdict)}, (instance(Client, w), instance(Server, w)))
    assert g.fanout[("client", "commands")] == (Target("server", "commands"),)
    assert g.fanout[("server", "verdicts")] == (Target("client", "verdicts", only_requester=True),)


@pytest.mark.parametrize(
    "instances,match",
    [
        ((instance(Brake, BRAKE),), "nothing writes it"),
        ((instance(Sensor, {"distance": "distance"}), instance(Sensor, {"distance": "distance"}, name="s2")), "2 writers"),
        ((instance(Sensor, {}),), "not wired"),
        ((instance(Sensor, {"distance": "nope"}),), "unknown service"),
        ((instance(Sensor, {"distance": "brake"}),), "does not match"),
        ((instance(Sensor, {"distance": "distance", "extra": "x"}),), "unknown ports"),
        ((instance(Sensor, {"distance": "distance"}), instance(Sensor, {"distance": "distance"})), "duplicate"),
    ],
)
def test_wiring_errors(instances: tuple[Instance, ...], match: str) -> None:
    with pytest.raises(GraphError, match=match):
        _ = Graph(SERVICES, instances)


def test_state_has_one_writer_events_many() -> None:
    m = {"mission": StateService(Mission)}
    with pytest.raises(GraphError, match="2 writers"):
        _ = Graph(m, (instance(Phases, {"mission": "mission"}), instance(Phases, {"mission": "mission"}, name="p2")))
    _ = Graph({"alarms": EventService(Alarm)}, (instance(Raiser, {"alarms": "alarms"}, name="a"), instance(Raiser, {"alarms": "alarms"}, name="b")))
    _ = Graph(m, (instance(Phases, {"mission": "mission"}), instance(Watch, {"mission": "mission"})))


def test_request_ports_pair_on_one_service() -> None:
    services = {"c": RequestService(OperatorCommand, CommandVerdict), "d": RequestService(OperatorCommand, CommandVerdict)}
    with pytest.raises(GraphError, match="as a request client"):
        _ = Graph(services, (instance(Client, {"commands": "c", "verdicts": "d"}), instance(Server, {"commands": "c", "verdicts": "c"})))
    with pytest.raises(GraphError, match="no server"):
        _ = Graph(services, (instance(Client, {"commands": "c", "verdicts": "c"}),))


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
    class Typo(AbstractNode[NoParams, WatchIn, Nothing]):
        name: str = "typo"
        params: NoParams = field(default_factory=NoParams)

        @override
        def triggers(self) -> Triggers:
            return (OnWrite("misison"),)

        @override
        def step(self, _inputs: WatchIn, _act: Activation, /) -> Nothing:
            return Nothing()

    with pytest.raises(TypeError, match="unknown input 'misison'"):
        _ = Typo()


def test_params_must_be_a_frozen_dataclass() -> None:
    @dataclass(slots=True)
    class Loose:
        gain: float = 1.0

    with pytest.raises(TypeError, match="must be a frozen dataclass"):

        @final
        @dataclass(slots=True)
        class _Bad(AbstractNode[Loose, WatchIn, Nothing]):  # pyright: ignore[reportUnusedClass]  # defining it is the test
            name: str = "bad"
            params: Loose = field(default_factory=Loose)

            @override
            def triggers(self) -> Triggers:
                return ()

            @override
            def step(self, _inputs: WatchIn, _act: Activation, /) -> Nothing:
                return Nothing()


def test_state_fields_must_not_be_init_fields() -> None:
    @final
    @dataclass(slots=True)
    class Settable(AbstractNode[NoParams, WatchIn, Nothing]):
        name: str = "settable"
        params: NoParams = field(default_factory=NoParams)
        count: int = 0  # state, but settable from outside: rejected

        @override
        def triggers(self) -> Triggers:
            return ()

        @override
        def step(self, _inputs: WatchIn, _act: Activation, /) -> Nothing:
            return Nothing()

    with pytest.raises(TypeError, match="init fields must be exactly name and params"):
        _ = Settable()


def test_a_step_cannot_change_a_param() -> None:
    brake = Brake()
    with pytest.raises(AttributeError):  # dataclasses.FrozenInstanceError
        brake.params.threshold_m = 9.0  # pyright: ignore[reportAttributeAccessIssue]  # the type checker rejects it too
