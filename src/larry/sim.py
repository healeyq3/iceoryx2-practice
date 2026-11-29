"""The sim conductor: it owns logical time, and nothing else (docs/lockstep.md §5-7).

The conductor holds one Schedule (larry.triggers) per node and talks to one
host per node. It never sees data: hosts report only which ports they wrote,
which clients they answered, and their WakeAt request (larry.host.Commit).

One instant t:

    t = the earliest next_time() of all schedules
    repeat (one *wave* per pass):
        due = every node whose schedule is due at t
        if none: the instant is over
        step phase:   each due host reads its inputs and steps; outputs held     (barrier)
        commit phase: each due host writes its outputs                            (barrier)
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

Hosts: LocalHost (in this process, memory bus; tests and quick runs) and, in
larry.launch, RemoteHost (a node process, over a pipe). Both implement
AbstractHost, so the conductor does not know which it drives.
"""

import abc
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Final, final, override

from larry.abstract import Module
from larry.clock import Time
from larry.graph import Graph
from larry.host import Commit, NodeHost, OnStep
from larry.transports.memory import Bus
from larry.triggers import Activation, Schedule

MAX_WAVES: Final = 64


class ZeroDelayLoop(RuntimeError):
    pass


class AbstractHost(Module, abc.ABC):
    """The conductor's handle on one node. `begin_*` may return before the work is
    done (a remote host); `end_*` waits for it. The conductor begins a phase on
    every host of the wave before it ends any, so remote nodes run in parallel."""

    __slots__ = ()

    @abc.abstractmethod
    def begin_start(self) -> None: ...

    @abc.abstractmethod
    def end_start(self) -> None: ...

    @abc.abstractmethod
    def begin_step(self, act: Activation) -> None: ...

    @abc.abstractmethod
    def end_step(self) -> None: ...

    @abc.abstractmethod
    def begin_commit(self) -> None: ...

    @abc.abstractmethod
    def end_commit(self) -> Commit: ...

    @abc.abstractmethod
    def close(self) -> None: ...


@final
class LocalHost(AbstractHost):
    __slots__ = ("_host", "_commit")

    def __init__(self, host: NodeHost) -> None:
        self._host = host
        self._commit: Commit | None = None

    @override
    def begin_start(self) -> None:
        self._host.start()

    @override
    def end_start(self) -> None:
        pass

    @override
    def begin_step(self, act: Activation) -> None:
        self._host.step(act)

    @override
    def end_step(self) -> None:
        pass

    @override
    def begin_commit(self) -> None:
        self._commit = self._host.commit()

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
    """Runs a graph in logical time on the given hosts (one per instance)."""

    __slots__ = ("graph", "hosts", "schedules", "t", "_on_wave")

    def __init__(self, graph: Graph, hosts: Mapping[str, AbstractHost], t0: Time = 0, on_wave: OnWave | None = None) -> None:
        if missing := sorted({i.name for i in graph.instances} ^ set(hosts)):
            raise ValueError(f"hosts and graph instances differ: {missing}")
        self.graph = graph
        self.hosts = dict(hosts)
        self.schedules = {i.name: Schedule.of(i.node.triggers(), t0) for i in graph.instances}
        self.t = t0
        self._on_wave = on_wave
        for h in self.hosts.values():
            h.begin_start()
        for h in self.hosts.values():
            h.end_start()

    def next_time(self) -> Time | None:
        return min((t for s in self.schedules.values() if (t := s.next_time()) is not None), default=None)

    def run_until(self, t_end: Time) -> None:
        """Run every instant t <= t_end."""
        while (t := self.next_time()) is not None and t <= t_end:
            self.instant(t)

    def instant(self, t: Time) -> None:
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
                self.hosts[name].begin_step(act)
            for name in acts:
                self.hosts[name].end_step()
            for name in acts:
                self.hosts[name].begin_commit()
            commits = {name: self.hosts[name].end_commit() for name in acts}
            for name, c in commits.items():
                self.schedules[name].wake_at(c.wake_at)
                for port in c.written:
                    for target in self.graph.fanout[(name, port)]:
                        if not target.only_requester or target.instance in c.replied_to:
                            self.schedules[target.instance].written(target.port, t)
        raise ZeroDelayLoop(f"t={t}: still stepping after {MAX_WAVES} waves; last wave: {stepped}")

    def close(self) -> None:
        for h in self.hosts.values():
            h.close()


def local(graph: Graph, t0: Time = 0, on_step: OnStep | None = None, on_wave: OnWave | None = None) -> Conductor:
    """The whole graph in this process, on one memory bus (a test harness)."""
    bus = Bus()
    hosts: dict[str, AbstractHost] = {i.name: LocalHost(NodeHost(i, bus.transport(i.name), on_step)) for i in graph.instances}
    return Conductor(graph, hosts, t0, on_wave)
