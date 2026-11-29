"""The iceoryx2 transport gives exactly the memory transport's semantics.

The same graphs run under the conductor twice: once on the memory bus, once
on iceoryx2 (ServiceType.Local, one process). Every step record must match.
"""

import itertools
import os
from collections.abc import Callable

import iceoryx2 as iox2
import pytest
from test_sim import brake_graph, request_graph
from toys import MS, AlarmLog, Phases, Raiser, Watch

from larry.system.graph import EventService, Graph, Instance, StateService
from larry.runtime.runner import NodeRunner, StepRecord
from larry.messages import Alarm, Mission
from larry.runtime.sim import AbstractNodeRunner, Conductor, LocalRunner, local
from larry.runtime.transports.iox import IoxServices, IoxTransport

_run = itertools.count()


def iox_sim(graph: Graph, on_step: list[StepRecord]) -> tuple[Conductor, IoxServices]:
    prefix = f"larry-test/{os.getpid()}/{next(_run)}"
    services = IoxServices(graph, prefix, iox2.ServiceType.Local)
    runners: dict[str, AbstractNodeRunner] = {
        i.name: LocalRunner(NodeRunner(i, IoxTransport(i.name, prefix, iox2.ServiceType.Local), on_step.append))
        for i in graph.instances
    }
    return Conductor(graph, runners), services


def records(graph: Graph, until: int, iox: bool) -> list[tuple[str, object, str, str]]:
    steps: list[StepRecord] = []
    if iox:
        sim, _services = iox_sim(graph, steps)
        sim.run_until(until)
    else:
        local(graph, on_step=steps.append).run_until(until)
    return [(r.node, r.act, repr(r.inputs), repr(r.outputs)) for r in steps]


def state_graph() -> Graph:
    s = {"mission": StateService(Mission)}
    return Graph(s, (Instance(Phases(), {"mission": "mission"}), Instance(Watch(), {"mission": "mission"}), Instance(Watch(name="w2", on_write=True), {"mission": "mission"})))


def event_graph() -> Graph:
    s = {"alarms": EventService(Alarm)}
    return Graph(s, (Instance(Raiser(name="a", alarm=1), {"alarms": "alarms"}), Instance(Raiser(name="b", alarm=2, period_ns=300 * MS), {"alarms": "alarms"}), Instance(AlarmLog(), {"alarms": "alarms"})))


@pytest.mark.parametrize("make", [brake_graph, state_graph, event_graph, request_graph], ids=lambda f: f.__name__)
def test_same_records_as_memory(make: Callable[[], Graph]) -> None:
    graph = make()
    expected = records(graph, 1000 * MS, iox=False)
    assert expected, "the graph should do something"
    assert records(graph, 1000 * MS, iox=True) == expected
