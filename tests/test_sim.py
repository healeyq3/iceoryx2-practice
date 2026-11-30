"""The conductor (larry.runtime.sim) on the in-process harness: the semantics of docs/lockstep.md §5-7."""

import math
from typing import Any

import pytest
from toys import MS, AlarmLog, Brake, Client, Echo, Phases, Raiser, Sensor, Server, Waker, Watch, instance

from larry.system.graph import EventService, Graph, RequestService, StateService, StreamService
from larry.runtime.runner import ContractError, StepRecord
from larry.messages import Alarm, BrakeCommand, CommandResult, CommandVerdict, Distance, Mission, OperatorCommand
from larry.core.ports import Latest
from larry.runtime.sim import Wave, ZeroDelayLoop, local
from larry.core.triggers import START, Missed, Tick, Wrote


def run(graph: Graph, until_ns: int) -> tuple[list[StepRecord], list[Wave]]:
    steps: list[StepRecord] = []
    waves: list[Wave] = []
    sim = local(graph, on_step=steps.append, on_wave=waves.append)
    sim.run_until(until_ns)
    return steps, waves


def brake_graph(start_m: float = 10.0, order: int = 1) -> Graph:
    services = {"distance": StreamService(Distance), "brake": StreamService(BrakeCommand), "alarms": EventService(Alarm)}
    instances = [
        instance(Sensor, {"distance": "distance"}, start_m=start_m),
        instance(Brake, {"distance": "distance", "brake": "brake", "alarms": "alarms"}),
    ]
    return Graph(services, tuple(instances[::order]))


def test_a_write_triggers_its_reader_at_the_same_time_in_the_next_wave() -> None:
    steps, waves = run(brake_graph(), 600 * MS)
    brake = [r for r in steps if r.node == "brake" and r.act.wrote("distance")]
    assert [r.act.t_ns for r in brake] == [k * 100 * MS for k in range(7)]  # no delay added
    assert waves[:2] == [Wave(0, 1, ("brake", "sensor")), Wave(0, 2, ("brake",))]
    engaged = [c for r in steps if r.node == "brake" for c in r.outputs.brake]
    assert len(engaged) == 1 and engaged[0].header.stamp_ns == 600 * MS  # 10 - 6 = 4 m < 5 m, at the sample's own t_ns


def test_inside_a_wave_node_order_does_not_matter() -> None:
    def summary(g: Graph) -> list[tuple[str, int, Any]]:
        steps, _ = run(g, 1000 * MS)
        return sorted((r.node, r.act.t_ns, repr(r.outputs)) for r in steps)

    assert summary(brake_graph(order=1)) == summary(brake_graph(order=-1))


def test_runs_are_deterministic() -> None:
    a, _ = run(brake_graph(), 2000 * MS)
    b, _ = run(brake_graph(), 2000 * MS)
    assert [(r.node, r.act, repr(r.inputs), repr(r.outputs)) for r in a] == [(r.node, r.act, repr(r.inputs), repr(r.outputs)) for r in b]


def test_two_runs_of_one_graph_share_no_node_state() -> None:
    g = brake_graph()
    a, _ = run(g, 2000 * MS)
    b, _ = run(g, 2000 * MS)  # the brake latched in run a; run b must start unlatched
    assert [(r.node, r.act, repr(r.outputs)) for r in a] == [(r.node, r.act, repr(r.outputs)) for r in b]


def test_deadline_fires_when_the_writer_is_silent() -> None:
    services = {"distance": StreamService(Distance), "brake": StreamService(BrakeCommand), "alarms": EventService(Alarm)}
    sensor = instance(Sensor, {"distance": "distance"}, period_ns=1000 * MS)  # slower than the 250 ms deadline
    brake = instance(Brake, {"distance": "distance", "brake": "brake", "alarms": "alarms"})
    steps, _ = run(Graph(services, (sensor, brake)), 600 * MS)
    missed = [r for r in steps if r.node == "brake" and r.act.missed("distance")]
    assert [r.act.t_ns for r in missed] == [250 * MS]  # 0 (write) + 250 ms
    assert math.isnan(missed[0].outputs.brake[0].distance_m)


def test_state_reader_sees_the_latest_value_and_whether_it_changed() -> None:
    services = {"mission": StateService(Mission)}
    g = Graph(services, (instance(Phases, {"mission": "mission"}, write_every=2), instance(Watch, {"mission": "mission"})))
    steps, _ = run(g, 500 * MS)
    seen: list[Latest[Mission]] = [r.inputs.mission for r in steps if r.node == "watch"]
    # phases writes at ticks 2 and 4 (t_ns = 100, 300 ms); watch reads at 0..500 in the same wave (Jacobi: before the write).
    assert [(m.value.phase if m.value else None, m.changed) for m in seen] == [
        (None, False), (None, False), (1, True), (1, False), (2, True), (2, False),
    ]


def test_state_on_write_reader_steps_only_on_writes() -> None:
    services = {"mission": StateService(Mission)}
    g = Graph(services, (instance(Phases, {"mission": "mission"}, write_every=2), instance(Watch, {"mission": "mission"}, on_write=True)))
    steps, _ = run(g, 500 * MS)
    acts = [r.act for r in steps if r.node == "watch"]
    assert [(a.t_ns, a.causes) for a in acts] == [(0, frozenset({START})), (100 * MS, frozenset({Wrote("mission")})), (300 * MS, frozenset({Wrote("mission")})), (500 * MS, frozenset({Wrote("mission")}))]


def test_event_ids_from_many_writers_collapse() -> None:
    services = {"alarms": EventService(Alarm)}
    g = Graph(services, (
        instance(Raiser, {"alarms": "alarms"}, name="a", alarm=2),
        instance(Raiser, {"alarms": "alarms"}, name="b", alarm=2),
        instance(Raiser, {"alarms": "alarms"}, name="c", alarm=1),
        instance(AlarmLog, {"alarms": "alarms"}),
    ))
    steps, _ = run(g, 0)
    log = [r.inputs.alarms for r in steps if r.node == "alarm_log" and r.act.wrote("alarms")]
    assert log == [frozenset({Alarm.OBSTACLE_TOO_CLOSE, Alarm.BATTERY_LOW})]


def request_graph(forget: bool = False) -> Graph:
    services = {"commands": RequestService(OperatorCommand, CommandVerdict)}
    return Graph(services, (
        instance(Client, {"commands": "commands", "verdicts": "commands"}),
        instance(Client, {"commands": "commands", "verdicts": "commands"}, name="other", period_ns=300 * MS),
        instance(Server, {"commands": "commands", "verdicts": "commands"}, forget=forget),
    ))


def test_request_and_reply_inside_one_instant() -> None:
    steps, waves = run(request_graph(), 100 * MS)
    assert [w for w in waves if w.t_ns == 100 * MS] == [
        Wave(100 * MS, 1, ("client",)),  # sends command 2
        Wave(100 * MS, 2, ("server",)),  # answers it
        Wave(100 * MS, 3, ("client",)),  # gets the verdict; "other" is not woken
    ]
    got = [r.inputs.verdicts for r in steps if r.node == "client" and r.act.wrote("verdicts")]
    assert [[(v.seq, v.response.result) for v in vs] for vs in got] == [[(1, CommandResult.DENIED)], [(2, CommandResult.ACCEPTED)]]


def test_a_server_must_answer_in_the_same_step() -> None:
    with pytest.raises(ContractError, match="got no reply"):
        run(request_graph(forget=True), 0)


def test_wake_at() -> None:
    steps, _ = run(Graph({}, (instance(Waker, {}),)), 100 * MS)
    assert [r.act.t_ns for r in steps] == [0, 10 * MS, 30 * MS, 60 * MS, 100 * MS]


def test_a_wake_up_request_must_be_after_the_step() -> None:
    with pytest.raises(ContractError, match="not after the step time"):
        run(Graph({}, (instance(Waker, {}, base_ns=0),)), 100 * MS)  # asks for its own step time


def test_a_zero_delay_loop_is_reported() -> None:
    services = {"ab": StreamService(Distance), "ba": StreamService(Distance)}
    g = Graph(services, (instance(Echo, {"inp": "ba", "out": "ab"}, name="a"), instance(Echo, {"inp": "ab", "out": "ba"}, name="b")))
    with pytest.raises(ZeroDelayLoop, match="t_ns=0"):
        run(g, 0)


def test_causes_name_the_trigger() -> None:
    steps, _ = run(brake_graph(), 0)
    assert [(r.node, r.act.causes) for r in steps] == [
        ("sensor", frozenset({START, Tick("period")})),  # wave 1, in graph order
        ("brake", frozenset({START})),
        ("brake", frozenset({Wrote("distance")})),
    ]
    assert Missed("distance") not in steps[-1].act.causes
