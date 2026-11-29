"""Runners: they execute graph instances (larry.graph) on a transport.

A node is a step function (larry.node). Runners own everything else: the
loop, the clock, the ports, shutdown, and the per-tick record (what the step
saw and produced; to-toss.md "log tick inputs").

- `run_node`: one node, free-running on its own clock. One per process.
- `run_lockstep`: several nodes in one process, in lockstep (docs/lockstep.md):
  every node reads y^{k-1}, then every node steps, then every node writes.
- `run_ticks`: the same loop, with the ticks from a tick source
  (`AbstractTicks`). `run_lockstep` counts them itself (`LocalTicks`); a process
  in a lockstep run across processes gets them from an external runner
  (larry.cosim.GrantedTicks).
"""

import abc
import itertools
from collections.abc import Callable, Iterable, Iterator
from dataclasses import dataclass, fields
from enum import IntEnum
from typing import TYPE_CHECKING, Any, Protocol, final, override, runtime_checkable

from larry.abstract import Module
from larry.clock import AbstractClock, Duration, Periodic, Shutdown, Time
from larry.ports import AbstractTransport, EventIn, EventOut, StreamIn, StreamOut

if TYPE_CHECKING:
    from larry.graph import Instance


@runtime_checkable
class TickSync(Protocol):
    """Optional transport capability, for transports that deliver asynchronously
    (e.g. ZMQ). In-memory and iceoryx2 deliver synchronously and do not need it.

    The one Protocol in larry, on purpose: the runtime *detects* this capability
    (`isinstance(transport, TickSync)`) rather than requiring it. Everything a
    class must implement is an abstract base class (larry.abstract).

    - `ready()`: block until all connections are up (no late-joiner loss).
    - `end_tick()`: mark "this node's outputs for the current tick are complete".
    """

    def ready(self) -> None: ...
    def end_tick(self) -> None: ...


@dataclass(frozen=True)
class TickRecord:
    """Exactly what one node saw and produced at one tick."""

    k: int
    t: Time
    node: str
    inputs: Any
    outputs: Any


type OnTick = Callable[[TickRecord], None]


class Wired:
    """A graph instance bound to a transport: reads Inputs, writes Outputs.

    Event ids cross the transport as ints and become the port's IntEnum here.
    """

    def __init__(self, instance: "Instance", transport: AbstractTransport) -> None:
        self.node = instance.node
        self._sync = transport if isinstance(transport, TickSync) else None
        self._readers: dict[str, Callable[[], tuple[Any, ...]]] = {}
        self._writers: dict[str, Callable[[Any], None]] = {}
        for name, port in instance.inputs.items():
            match port:
                case StreamIn():
                    self._readers[name] = transport.stream_reader(port).take
                case EventIn():
                    self._readers[name] = _typed_events(transport.event_reader(port).take, port.type)
        for name, port in instance.outputs.items():
            match port:
                case StreamOut():
                    self._writers[name] = transport.stream_writer(port).write
                case EventOut():
                    self._writers[name] = _int_events(transport.event_writer(port).write)

    def read(self) -> Any:
        return self.node.inputs(**{name: take() for name, take in self._readers.items()})

    def write(self, out: Any) -> None:
        for f in fields(out):
            write = self._writers[f.name]
            for item in getattr(out, f.name):
                write(item)
        if self._sync is not None:
            self._sync.end_tick()

    def ready(self) -> None:
        if self._sync is not None:
            self._sync.ready()


def _typed_events(take: Callable[[], tuple[int, ...]], enum: type[IntEnum]) -> Callable[[], tuple[IntEnum, ...]]:
    return lambda: tuple(enum(i) for i in take())


def _int_events(write: Callable[[int], None]) -> Callable[[IntEnum], None]:
    return lambda e: write(int(e))


def run_node(
    instance: "Instance",
    transport: AbstractTransport,
    clock: AbstractClock,
    period: Duration,
    shutdown: Shutdown | None = None,
    *,
    max_ticks: int | None = None,
    on_tick: OnTick | None = None,
) -> Periodic:
    """Free-running loop: read, step, write, sleep until the next tick."""
    node = instance.node
    wired = Wired(instance, transport)
    wired.ready()
    state = node.init()
    schedule = Periodic(clock, period)
    t, k = schedule.deadline, 0
    while (shutdown is None or not shutdown.requested) and (max_ticks is None or k < max_ticks):
        inputs = wired.read()
        state, outputs = node.step(state, inputs, t)
        wired.write(outputs)
        if on_tick is not None:
            on_tick(TickRecord(k, t, node.name, inputs, outputs))
        k += 1
        t = schedule.wait_next()
    return schedule


type Tick = tuple[int, Time]
"""(k, t_k): a tick index and its time."""


class AbstractTicks(Module, abc.ABC):
    """A tick source: whoever owns time in a lockstep run (docs/lockstep.md §6)."""

    __slots__ = ()

    @abc.abstractmethod
    def start(self) -> None:
        """Return when tick 0 may start. Call after this process has created all its ports."""

    @abc.abstractmethod
    def __iter__(self) -> Iterator[Tick]:
        """The ticks, in order. Asking for the next tick reports the previous one complete."""


@final
class LocalTicks(AbstractTicks):
    """Ticks t_k = t0 + k h for k < `ticks` (None: forever), until `shutdown`."""

    __slots__ = ("_t0", "_period", "_ticks", "_shutdown")

    def __init__(self, t0: Time, period: Duration, ticks: int | None, shutdown: Shutdown | None = None) -> None:
        self._t0 = t0
        self._period = period
        self._ticks = ticks
        self._shutdown = shutdown

    @override
    def start(self) -> None:
        pass

    @override
    def __iter__(self) -> Iterator[Tick]:
        for k in itertools.count() if self._ticks is None else range(self._ticks):
            if self._shutdown is not None and self._shutdown.requested:
                return
            yield k, self._t0 + k * self._period


def run_ticks(
    instances: Iterable[tuple["Instance", AbstractTransport]],
    clock: AbstractClock,
    ticks: AbstractTicks,
    *,
    on_tick: OnTick | None = None,
) -> None:
    """Lockstep (Jacobi form): all reads, then all steps, then all writes, once per tick of `ticks`.

    Reading everything before anyone writes is what makes each node see exactly
    the previous tick's outputs, independent of node order. Across processes,
    the transports' end-of-tick markers give the same guarantee (TickSync).
    """
    wired = [Wired(instance, transport) for instance, transport in instances]
    ticks.start()  # every process has its ports: no writer can miss a reader
    for w in wired:  # after all ports exist, so every writer knows its readers
        w.ready()
    states = [w.node.init() for w in wired]
    for k, t in ticks:
        clock.sleep_until(t)
        inputs = [w.read() for w in wired]
        results = [w.node.step(s, i, t) for w, s, i in zip(wired, states, inputs)]
        states = [s for s, _ in results]
        for w, (_, out), i in zip(wired, results, inputs):
            w.write(out)
            if on_tick is not None:
                on_tick(TickRecord(k, t, w.node.name, i, out))


def run_lockstep(
    instances: Iterable[tuple["Instance", AbstractTransport]],
    clock: AbstractClock,
    period: Duration,
    ticks: int | None,
    *,
    on_tick: OnTick | None = None,
    shutdown: Shutdown | None = None,
) -> None:
    """In-process lockstep: `run_ticks` with ticks t_k = now + k * period.

    With a real clock this paces a group of nodes in one process (larry.run
    group): lockstep among themselves, free-running towards everything else.
    `ticks=None` runs until `shutdown` is requested.
    """
    run_ticks(instances, clock, LocalTicks(clock.now(), period, ticks, shutdown), on_tick=on_tick)
