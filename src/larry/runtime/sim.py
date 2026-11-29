"""The sim conductor: it owns logical time, and nothing else (docs/lockstep.md §5-7).

The conductor holds one Schedule (larry.core.triggers) per node and talks to one
runner per node. It never sees data: runners report only which ports they wrote,
which clients they answered, and their WakeAt request (larry.runtime.runner.Commit).

One instant t:

    t = the earliest next_time() of all schedules
    repeat (one *wave* per pass):
        due = every node whose schedule is due at t
        if none: the instant is over
        step phase:   each due runner reads its inputs and steps; outputs held     (barrier)
        commit phase: each due runner writes its outputs                            (barrier)
        for each written port: the readers that trigger on it are written at t
                               (so they are due at t: the next wave)

A write at t reaches its readers at t: nothing is added to the time. The
waves only order the steps inside the instant (like VHDL delta cycles). Inside
a wave, every node reads what was committed before the wave, so the order of
nodes in a wave does not matter. A node can step more than once at the same t,
once per wave that triggers it.

A cycle of OnWrite triggers where every node writes on every step would never
leave the instant. The conductor stops after MAX_WAVES waves at one t with
ZeroDelayLoop, naming the nodes. That is a design error in the graph (as an
algebraic loop is in Simulink): break it with a timer, or by writing only on
change.

Runners: LocalRunner (in this process, memory bus; tests and quick runs) and
larry.runtime.remote.RemoteRunner (a node process, over a pipe; larry.runtime.launch uses it). Both implement
AbstractNodeRunner, so the conductor does not know which it drives.
"""

import abc
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Final, final, override

from larry.core.abstract import Module
from larry.core.clock import Time
from larry.system.graph import Graph
from larry.runtime.runner import Commit, NodeRunner, OnStep
from larry.runtime.transports.memory import Bus
from larry.core.triggers import Activation, Schedule

MAX_WAVES: Final = 64


class ZeroDelayLoop(RuntimeError):
    """Nodes kept triggering each other at one t for more than MAX_WAVES waves (a design error in the graph)."""


class AbstractNodeRunner(Module, abc.ABC):
    """The conductor's handle on one node: start it, step it, commit it, close it.

    Each phase is split in two. `begin_*` may return before the work is done (a remote
    runner only sends the command); `end_*` waits for it. The conductor begins a phase on
    every runner of the wave before it ends any, so node processes run in parallel.

    Implementations: LocalRunner (same process) and larry.runtime.remote.RemoteRunner (a node process).
    """

    __slots__ = ()

    @abc.abstractmethod
    def begin_start(self) -> None:
        """Begin `NodeRunner.start` (make the node's initial state)."""

    @abc.abstractmethod
    def end_start(self) -> None:
        """Wait until the start is done."""

    @abc.abstractmethod
    def begin_step(self, act: Activation) -> None:
        """Begin `NodeRunner.step(act)`: read the inputs, step, hold the outputs."""

    @abc.abstractmethod
    def end_step(self) -> None:
        """Wait until the step is done."""

    @abc.abstractmethod
    def begin_commit(self) -> None:
        """Begin `NodeRunner.commit`: write the held outputs."""

    @abc.abstractmethod
    def end_commit(self) -> Commit:
        """Wait until the commit is done; return its report (which ports were written, and so on)."""

    @abc.abstractmethod
    def close(self) -> None:
        """Release the node (for a remote runner: stop its process)."""


@final
class LocalRunner(AbstractNodeRunner):
    """A NodeRunner in this process. Each `begin_*` does the work at once; `end_*` only returns the result."""

    __slots__ = ("_runner", "_commit")

    def __init__(self, runner: NodeRunner) -> None:
        self._runner = runner
        self._commit: Commit | None = None

    @override
    def begin_start(self) -> None:
        self._runner.start()

    @override
    def end_start(self) -> None:
        pass

    @override
    def begin_step(self, act: Activation) -> None:
        self._runner.step(act)

    @override
    def end_step(self) -> None:
        pass

    @override
    def begin_commit(self) -> None:
        self._commit = self._runner.commit()

    @override
    def end_commit(self) -> Commit:
        assert self._commit is not None
        commit, self._commit = self._commit, None
        return commit

    @override
    def close(self) -> None:
        pass


@final
@dataclass(frozen=True, slots=True)
class Wave:
    """One wave, for tracing: the instant, the wave number in it, and who stepped."""

    t: Time
    n: int
    nodes: tuple[str, ...]


type OnWave = Callable[[Wave], None]


@final
class Conductor:
    """Runs a graph in logical time: it decides when each node steps, and at which t.

    It keeps the trigger state (a Schedule) of every node, and drives one runner per
    instance through instants and waves (the module docstring). It never sees data,
    only each commit's report. The constructor starts every node (t0: the Start activation).

    Who uses it: `local` (tests, `--local`), and `larry.runtime.launch` in sim mode with
    one RemoteRunner per node process. Both give the same steps, line for line.
    """

    __slots__ = ("graph", "runners", "schedules", "t", "_on_wave")

    def __init__(self, graph: Graph, runners: Mapping[str, AbstractNodeRunner], t0: Time = 0, on_wave: OnWave | None = None) -> None:
        if missing := sorted({i.name for i in graph.instances} ^ set(runners)):
            raise ValueError(f"runners and graph instances differ: {missing}")
        self.graph = graph
        self.runners = dict(runners)
        self.schedules = {i.name: Schedule.of(i.node.triggers(), t0) for i in graph.instances}
        self.t = t0
        self._on_wave = on_wave
        for r in self.runners.values():
            r.begin_start()
        for r in self.runners.values():
            r.end_start()

    def next_time(self) -> Time | None:
        """The earliest time any node is due (a timer, a deadline, a WakeAt); None if no node will ever step again."""
        return min((t for s in self.schedules.values() if (t := s.next_time()) is not None), default=None)

    def run_until(self, t_end: Time) -> None:
        """Run every instant t <= t_end."""
        while (t := self.next_time()) is not None and t <= t_end:
            self.instant(t)

    def instant(self, t: Time) -> None:
        """Run every wave at time t, until no node is due at t.

        Example: the brake has OnWrite("distance"). At t, wave 1 steps the sim world (its
        timer is due), which writes a distance sample stamped t. That write makes the
        brake due at t, so the brake steps in wave 2, at the same t, and reads the sample.
        "An earlier wave" means exactly this: a step at the same t whose writes caused this one.

        Raises ZeroDelayLoop after MAX_WAVES waves.
        """
        self.t = t
        stepped: list[str] = []
        for n in range(1, MAX_WAVES + 1):
            acts = {name: act for name, s in self.schedules.items() if s.next_time() == t and (act := s.take(t)) is not None}
            if not acts:
                return
            stepped = sorted(acts)
            if self._on_wave is not None:
                self._on_wave(Wave(t, n, tuple(stepped)))
            for name, act in acts.items():
                self.runners[name].begin_step(act)
            for name in acts:
                self.runners[name].end_step()
            for name in acts:
                self.runners[name].begin_commit()
            commits = {name: self.runners[name].end_commit() for name in acts}
            # Feed the reports back into the schedules: each write marks the readers' OnWrite
            # and Deadline triggers at t, which makes them due in the next wave.
            # A ReplyIn reader (only_requester) is marked only if it got a reply.
            for name, c in commits.items():
                self.schedules[name].wake_at(c.wake_at)
                for port in c.written:
                    for target in self.graph.fanout[(name, port)]:
                        if not target.only_requester or target.instance in c.replied_to:
                            self.schedules[target.instance].written(target.port, t)
        raise ZeroDelayLoop(f"t={t}: still stepping after {MAX_WAVES} waves; last wave: {stepped}")

    def close(self) -> None:
        """Close every runner (stops the node processes of a sim across processes)."""
        for r in self.runners.values():
            r.close()


def local(graph: Graph, t0: Time = 0, on_step: OnStep | None = None, on_wave: OnWave | None = None) -> Conductor:
    """The whole graph in this process, on one memory bus (a test harness)."""
    bus = Bus()
    runners: dict[str, AbstractNodeRunner] = {i.name: LocalRunner(NodeRunner(i, bus.transport(i.name), on_step)) for i in graph.instances}
    return Conductor(graph, runners, t0, on_wave)
