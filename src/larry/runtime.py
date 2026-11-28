"""Nodes and runners.

A node is a step function plus typed Inputs/Outputs dataclasses whose fields
declare ports (larry.ports). The node never touches a transport or a clock:

    (state', outputs) = node.step(state, inputs, t)

Runners own everything else: the loop, the clock, the ports, shutdown, and the
per-tick record (what the step saw and produced; to-toss.md "log tick inputs").

- `run_node`: one node, free-running on its own clock. One per process.
- `run_lockstep`: several nodes in one process, in lockstep (docs/lockstep.md):
  every node reads y^{k-1}, then every node steps, then every node writes.
  Cross-process lockstep is step 5.
"""

from collections.abc import Callable, Iterable
from dataclasses import dataclass, fields
from typing import Any, Protocol, runtime_checkable

from larry.clock import Clock, Duration, Periodic, Shutdown, Time
from larry.ports import (
    EventIn,
    EventOut,
    EventReader,
    EventWriter,
    StreamIn,
    StreamOut,
    StreamReader,
    StreamWriter,
    Transport,
    input_ports,
    output_ports,
)


class Node[S, I, O](Protocol):
    """A step function with declared ports. Implementations should be stateless
    objects: all mutable state goes in S and is passed through `step`."""

    @property
    def name(self) -> str: ...
    @property
    def inputs(self) -> type[I]: ...
    @property
    def outputs(self) -> type[O]: ...

    def init(self) -> S: ...
    def step(self, state: S, inputs: I, t: Time) -> tuple[S, O]: ...


@runtime_checkable
class TickSync(Protocol):
    """Optional transport capability, for transports that deliver asynchronously
    (e.g. ZMQ). In-memory and iceoryx2 deliver synchronously and do not need it.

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


class Wired[S, I, O]:
    """A node bound to a transport: reads Inputs from ports, writes Outputs to ports."""

    def __init__(self, node: Node[S, I, O], transport: Transport) -> None:
        self.node = node
        self._sync = transport if isinstance(transport, TickSync) else None
        self._readers: dict[str, StreamReader[Any] | EventReader] = {}
        self._writers: dict[str, StreamWriter[Any] | EventWriter] = {}
        for name, port in input_ports(node.inputs).items():
            match port:
                case StreamIn():
                    self._readers[name] = transport.stream_reader(port)
                case EventIn():
                    self._readers[name] = transport.event_reader(port)
        for name, port in output_ports(node.outputs).items():
            match port:
                case StreamOut():
                    self._writers[name] = transport.stream_writer(port)
                case EventOut():
                    self._writers[name] = transport.event_writer(port)

    def read(self) -> I:
        return self.node.inputs(**{name: r.take() for name, r in self._readers.items()})

    def write(self, out: O) -> None:
        for f in fields(out):  # pyright: ignore[reportArgumentType]  # O is a dataclass (checked by output_ports)
            writer = self._writers[f.name]
            for item in getattr(out, f.name):
                writer.write(item)
        if self._sync is not None:
            self._sync.end_tick()

    def ready(self) -> None:
        if self._sync is not None:
            self._sync.ready()


def run_node[S, I, O](
    node: Node[S, I, O],
    transport: Transport,
    clock: Clock,
    period: Duration,
    shutdown: Shutdown | None = None,
    *,
    max_ticks: int | None = None,
    on_tick: OnTick | None = None,
) -> Periodic:
    """Free-running loop: read, step, write, sleep until the next tick."""
    wired = Wired(node, transport)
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


def run_lockstep(
    nodes: Iterable[tuple[Node[Any, Any, Any], Transport]],
    clock: Clock,
    period: Duration,
    ticks: int,
    *,
    on_tick: OnTick | None = None,
) -> None:
    """In-process lockstep (Jacobi form): all reads, then all steps, then all writes.

    Reading everything before anyone writes is what makes each node see exactly
    the previous tick's outputs, independent of node order.
    """
    wired = [Wired(node, transport) for node, transport in nodes]
    for w in wired:  # after all ports exist, so every writer knows its readers
        w.ready()
    states = [w.node.init() for w in wired]
    t0 = clock.now()
    for k in range(ticks):
        t = t0 + k * period
        clock.sleep_until(t)
        inputs = [w.read() for w in wired]
        results = [w.node.step(s, i, t) for w, s, i in zip(wired, states, inputs)]
        states = [s for s, _ in results]
        for w, (_, out), i in zip(wired, results, inputs):
            w.write(out)
            if on_tick is not None:
                on_tick(TickRecord(k, t, w.node.name, i, out))
