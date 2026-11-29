"""Replay: recorded tick inputs back into the real node code, outputs checked bit for bit
(docs/recording.md §3).

Two forms:

- `replay_node`: one node, from its own recorded inputs, at the recorded tick
  times. Pure: no transport, no clock. Valid for every recording, free-running
  ones included: the recording holds what the node read, whatever the arrival
  times were. So a nondeterministic real-time run becomes a deterministic
  reproduction, node by node.
- `replay_subgraph`: the `live` nodes run together in lockstep (`run_ticks`) on
  an in-memory bus, at the recorded ticks. The other nodes (bridges, sim world,
  fakes) do not run: a live node's port on a service that one of them writes
  reads the live node's own recorded reads (`Scripted`, a transport adapter).
  Per reader, not per writer: in a free-running group two readers of one
  service can read at different moments and so get different samples. What the
  live nodes write to each other goes over the bus, one tick per hop, as in the
  recorded run. So the live nodes must share one tick sequence: one lockstep
  run, or one `group` process.

A replay with another config (a what-if: a changed parameter) gives
`Divergence`s: where the outputs first differ from the recording. Without
`what_if=True`, a config other than the recorded one is an error.
"""

from collections.abc import Collection, Iterable, Iterator, Mapping, Sequence
from dataclasses import dataclass
from typing import Any, final, override

from larry.clock import ManualClock
from larry.config import Resolved
from larry.graph import Instance
from larry.message import Message
from larry.node import AbstractNode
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
from larry.recording import Recording, RecordingError, items
from larry.runtime import AbstractTicks, Tick, TickRecord, run_ticks
from larry.transports.link import Loss, Lossy
from larry.transports.memory import Bus


@final
@dataclass(frozen=True)
class Divergence:
    """The first tick at which a replayed port differs from the recording."""

    k: int
    t: int
    node: str
    port: str  # "in.<port>" or "out.<port>"
    recorded: tuple[Any, ...]
    replayed: tuple[Any, ...]


def check_config(rec: Recording, cfg: Resolved, what_if: bool) -> None:
    if cfg.hash != rec.cfg.hash and not what_if:
        raise RecordingError(f"config {cfg.hash} is not the recorded config {rec.cfg.hash}; a what-if replay must say so")


def _check_ports(rec: Recording, cfg: Resolved, name: str) -> None:
    old, new = rec.cfg.graph.instance(name), cfg.graph.instance(name)
    if old.inputs != new.inputs or old.outputs != new.outputs:
        raise RecordingError(f"{name}: the config changes its ports or wiring; the recording does not fit")


def replay_node(node: AbstractNode[Any, Any, Any], recorded: Iterable[TickRecord]) -> Iterator[TickRecord]:
    """Step `node` on the recorded inputs, at the recorded tick times. Pure: no transport, no clock."""
    state = node.init()
    for r in recorded:
        state, outputs = node.step(state, r.inputs, r.t)
        yield TickRecord(r.k, r.t, node.name, r.inputs, outputs)


def first_divergence(recorded: Sequence[TickRecord], replayed: Iterable[TickRecord]) -> Divergence | None:
    """The first port, in tick order, whose replayed values differ from the recorded ones (bytes, as Message.__eq__)."""
    for a, b in zip(recorded, replayed, strict=True):
        if (a.k, a.t, a.node) != (b.k, b.t, b.node):
            raise RecordingError(f"replay out of step: recorded {(a.k, a.t, a.node)}, replayed {(b.k, b.t, b.node)}")
        for (port, x), (_, y) in zip(items(a), items(b), strict=True):
            if x != y:
                return Divergence(a.k, a.t, a.node, port, x, y)
    return None


def replay_nodes(rec: Recording, cfg: Resolved | None = None, names: Collection[str] = (), *, what_if: bool = False) -> dict[str, Divergence | None]:
    """Replay each node (default: every recorded node) from its own recorded inputs."""
    cfg = rec.cfg if cfg is None else cfg
    check_config(rec, cfg, what_if)
    out: dict[str, Divergence | None] = {}
    for name in names or rec.nodes:
        if name not in rec.records:
            raise RecordingError(f"node {name!r} is not in the recording; have {list(rec.nodes)}")
        _check_ports(rec, cfg, name)
        out[name] = first_divergence(rec.records[name], replay_node(cfg.graph.instance(name).node, rec.records[name]))
    return out


# --- the subgraph ---------------------------------------------------------------------------------


@final
class _Script[T](AbstractStreamReader[Any], AbstractEventReader):
    """A reader that returns, at its n-th take, the n-th recorded read. A runner takes each port once per tick."""

    __slots__ = ("_reads", "_n")

    def __init__(self, reads: Sequence[tuple[T, ...]]) -> None:
        self._reads = reads
        self._n = 0

    @override
    def take(self) -> tuple[Any, ...]:
        if self._n >= len(self._reads):
            raise RecordingError(f"replay ran past the {len(self._reads)} recorded ticks")
        self._n += 1
        return self._reads[self._n - 1]


@final
class Scripted(AbstractTransport):
    """`inner`, except that the services in `reads` are read from a recording (per tick, oldest first)."""

    __slots__ = ("_inner", "_reads")

    def __init__(self, inner: AbstractTransport, reads: Mapping[str, Sequence[tuple[Any, ...]]]) -> None:
        self._inner = inner
        self._reads = dict(reads)

    @override
    def stream_reader[T: Message](self, port: StreamIn[T]) -> AbstractStreamReader[T]:
        reads = self._reads.get(port.service)
        return self._inner.stream_reader(port) if reads is None else _Script(reads)

    @override
    def stream_writer[T: Message](self, port: StreamOut[T]) -> AbstractStreamWriter[T]:
        return self._inner.stream_writer(port)

    @override
    def event_reader(self, port: EventIn[Any]) -> AbstractEventReader:
        reads = self._reads.get(port.service)
        return self._inner.event_reader(port) if reads is None else _Script([tuple(int(e) for e in r) for r in reads])

    @override
    def event_writer(self, port: EventOut[Any]) -> AbstractEventWriter:
        return self._inner.event_writer(port)


@final
class RecordedTicks(AbstractTicks):
    """The recorded ticks (k, t_k)."""

    __slots__ = ("_ticks",)

    def __init__(self, ticks: Sequence[Tick]) -> None:
        self._ticks = ticks

    @override
    def start(self) -> None:
        pass

    @override
    def __iter__(self) -> Iterator[Tick]:
        return iter(self._ticks)


def _check_links(rec: Recording, cfg: Resolved, live: Collection[str]) -> None:
    """A link between two live nodes replays on the in-memory bus: one tick per hop. That is
    what a lockstep run gives, not a free-running one (UDP delivers whenever it does)."""
    writers = {p.service: i.name for i in cfg.graph.instances for p in i.outputs.values()}
    for name in live:
        if rec.unit_of(name).clock == "manual":
            continue
        for port in cfg.graph.instance(name).inputs.values():
            if port.service in cfg.links and writers[port.service] in live:
                raise RecordingError(
                    f"{name}: link {port.service!r} from live node {writers[port.service]!r} was free-running UDP; "
                    "replay one of the two from the recording"
                )


def _outside_reads(rec: Recording, inst: Instance, live: Collection[str], writers: Mapping[str, str], ticks: int) -> dict[str, list[tuple[Any, ...]]]:
    """Per input service of `inst` that a node outside `live` writes: what `inst` read, per tick."""
    out: dict[str, list[tuple[Any, ...]]] = {}
    for port_name, port in inst.inputs.items():
        if writers[port.service] not in live:
            out[port.service] = [getattr(r.inputs, port_name) for r in rec.records[inst.name][:ticks]]
    return out


def replay_subgraph(rec: Recording, live: Collection[str], cfg: Resolved | None = None, *, what_if: bool = False) -> tuple[list[TickRecord], dict[str, Divergence | None]]:
    """Run `live` together, everything else from the recording (see the module docstring); returns
    the live nodes' replayed records and, per live node, its first divergence (inputs or outputs)."""
    cfg = rec.cfg if cfg is None else cfg
    check_config(rec, cfg, what_if)
    if unknown := sorted(set(live) - set(rec.records)):
        raise RecordingError(f"live nodes {unknown} are not in the recording")
    for name in live:
        _check_ports(rec, cfg, name)
    sequences = {name: [(r.k, r.t) for r in rec.records[name]] for name in live}
    ticks = min(len(s) for s in sequences.values())
    common = sequences[next(iter(live))][:ticks]
    if any(s[:ticks] != common for s in sequences.values()):
        raise RecordingError("the live nodes have different tick times: they must come from one lockstep run or one group")
    _check_links(rec, cfg, live)

    writers = {p.service: i.name for i in cfg.graph.instances for p in i.outputs.values()}
    bus = Bus()
    losses = {name: Loss(lk.loss, lk.seed) for name, lk in cfg.links.items()}  # live writers drop as recorded
    pairs: list[tuple[Instance, AbstractTransport]] = []
    for name in live:
        inst = cfg.graph.instance(name)
        inner: AbstractTransport = Lossy(bus.transport(name), losses) if losses else bus.transport(name)
        pairs.append((inst, Scripted(inner, _outside_reads(rec, inst, live, writers, ticks))))
    records: list[TickRecord] = []
    run_ticks(pairs, ManualClock(), RecordedTicks(common), on_tick=records.append)
    return records, {name: first_divergence(rec.records[name][:ticks], [r for r in records if r.node == name]) for name in live}
