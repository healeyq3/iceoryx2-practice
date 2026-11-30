"""The runner: one node, bound to one transport. One runner per process.

    runner = NodeRunner(instance, transport)
    runner.step(activation)      # read inputs, step the node, hold the outputs
    report = runner.commit()     # write the held outputs (stamped act.t_ns), notify

Two phases, because the sim conductor needs them (larry.runtime.sim): every node of
a wave reads before any node of that wave writes. The real-time loop
(larry.runtime.realtime) calls step and commit back to back.

The runner owns the node's state between steps, turns transport data into the
Inputs dataclass and the Outputs dataclass into writes, and checks the port
contracts that types cannot (a server answers each request in the same step;
client sequence numbers increase; a wake-up request is in the future).

`Commit` is what the conductor or the real-time loop needs to know after a commit, and nothing more:
which ports were written (for OnWrite and Deadline triggers downstream),
which clients got a reply, and the node's wake-up request. Never the data.
"""

from collections.abc import Callable
from dataclasses import dataclass
from enum import IntEnum
from typing import Any, final

from larry.system.graph import Instance
from larry.core.message import Message
from larry.core.node import wake_at_ns_of
from larry.core.ports import (
    EventIn,
    EventOut,
    Incoming,
    Latest,
    Outgoing,
    Reply,
    ReplyIn,
    ReplyOut,
    RequestIn,
    RequestOut,
    StateIn,
    StateOut,
    StreamIn,
    StreamOut,
)
from larry.runtime.transport import AbstractClient, AbstractServer, AbstractTransport
from larry.core.triggers import Activation


class ContractError(RuntimeError):
    """A node broke a port contract that its types could not express."""


@final
@dataclass(frozen=True, slots=True)
class Commit:
    """What one commit did, without the data: returned by `NodeRunner.commit`.

    The sim conductor uses it to find the next wave; the real-time loop uses only `wake_at_ns`.
    """

    written: frozenset[str]
    """Output ports written in this commit (a `None` State output or an empty tuple is not a write)."""
    replied_to: frozenset[str]
    """Clients (instance names) that got a reply. A ReplyIn reader triggers only if it is one of them."""
    wake_at_ns: int | None
    """The node's `wake_at_ns()` after this step (larry.core.node.AbstractWakingNode; None: no request)."""


@final
@dataclass(frozen=True, slots=True)
class StepRecord:
    """Exactly what one step saw and produced (for logs, recording and replay)."""

    node: str
    """The instance name."""
    act: Activation
    """Why the node stepped, and at which t_ns."""
    inputs: Any
    """The node's Inputs dataclass, as given to `step`."""
    outputs: Any
    """The node's Outputs dataclass, as returned by `step` (before it is written)."""
    wake_at_ns: int | None
    """The node's wake-up request after the step (`wake_at_ns_of`); None for a node that never wakes."""


type OnStep = Callable[[StepRecord], None]
"""A hook called after every step, with what the step saw and produced (printers, the recorder)."""


def each_step(hooks: list[OnStep]) -> OnStep:
    """Combine hooks into one OnStep that calls each in order (printer, tracer, recorder, ...)."""

    def call(r: StepRecord) -> None:
        for h in hooks:
            h(r)

    return call


@final
class NodeRunner:
    """Runs one node instance on one transport: the only code between a node and the messaging.

    The node gets an Inputs value and returns an Outputs value; it keeps its own state.
    The runner does the rest:

    - At construction it makes the node (`instance.make()`) and opens one transport
      endpoint per port (readers for inputs, writers for outputs; a server for
      RequestIn, a client for RequestOut).
    - `step(act)` reads every input port, builds the Inputs dataclass, calls
      `node.step(inputs, act)`, and holds the outputs.
    - `commit()` writes the held outputs, stamped `act.t_ns`, and returns a `Commit`.

    Who calls it: the real-time loop (`run_realtime`) calls step then commit at once.
    The sim conductor (`larry.runtime.sim`) calls step on every node of a wave, then
    commit on every node of the wave, so no node in a wave sees another's outputs of that wave.
    In a node process under sim, `larry.runtime.proc` calls it on the conductor's orders.

    The runner also checks the port contracts that types cannot (raises ContractError):
    a server replies to each request in the step that took it, exactly once;
    a client's request seq numbers increase; a wake-up request is after the step time.
    """

    __slots__ = ("instance", "_node", "_read", "_write", "_held", "_on_step", "_open", "_replied", "_last_seq")

    def __init__(self, instance: Instance, transport: AbstractTransport, on_step: OnStep | None = None) -> None:
        self.instance = instance
        self._node = instance.make()  # this runner's own node: it keeps its state between steps
        # input port -> a function that reads the port now and returns the value of that
        # Inputs field (a tuple of messages, a Latest, a frozenset of event ids, ...).
        self._read: dict[str, Callable[[], object]] = {}
        # output port -> a function that writes that Outputs field, stamped t_ns, and
        # returns whether anything was written (None and empty tuples write nothing).
        self._write: dict[str, Callable[[int, Any], bool]] = {}
        self._held: tuple[Activation, Any, int | None] | None = None  # (act, outputs, wake_at_ns) between step and commit
        self._on_step = on_step
        self._open: dict[str, frozenset[Any]] = {}  # server port -> request ids taken this step
        self._replied: set[str] = set()  # clients answered in this commit
        self._last_seq: dict[str, int] = {}  # client port -> last seq sent
        servers: dict[str, AbstractServer[Any, Any]] = {}
        clients: dict[str, AbstractClient[Any, Any]] = {}
        # Inputs first, except ReplyIn; servers are kept so ReplyOut can reply through them.
        for port, spec in instance.inputs.items():
            service = instance.service(port)
            match spec:
                case StreamIn():
                    self._read[port] = transport.stream_reader(service, spec.type, spec.depth).take
                case StateIn():
                    self._read[port] = self._state_input(transport.state_reader(service, spec.type).read)
                case EventIn():
                    self._read[port] = _typed_events(transport.event_reader(service).take, spec.type)
                case RequestIn():
                    servers[service] = transport.server(service, spec.request, spec.reply)
                    self._read[port] = self._requests(port, servers[service])
                case ReplyIn():
                    pass  # after the outputs: it needs the client made for the RequestOut
        # Outputs; clients are kept so ReplyIn can take the replies from them.
        for port, spec in instance.outputs.items():
            service = instance.service(port)
            match spec:
                case StreamOut():
                    self._write[port] = _each(transport.stream_writer(service, spec.type).write)
                case StateOut():
                    self._write[port] = _optional(transport.state_writer(service, spec.type).write)
                case EventOut():
                    self._write[port] = _event_set(transport.event_writer(service).write)
                case ReplyOut():
                    self._write[port] = self._replies(servers[service])
                case RequestOut():
                    clients[service] = transport.client(service, spec.request, spec.reply)
                    self._write[port] = self._sends(port, clients[service])
        # Last, ReplyIn: it reads from the client that its RequestOut port made.
        for port, spec in instance.inputs.items():
            if isinstance(spec, ReplyIn):
                self._read[port] = clients[instance.service(port)].take

    @property
    def name(self) -> str:
        """The instance name (from the graph)."""
        return self.instance.name

    def step(self, act: Activation) -> None:
        """Read every input, step the node, and hold its outputs until `commit`.

        Reading takes what arrived since the last step (streams, events, requests, replies)
        and the latest value of each State. Nothing is written here.
        """
        if self._held is not None:
            raise RuntimeError(f"{self.name}: step before the previous step was committed")
        inputs = self.instance.node_type.inputs(**{port: read() for port, read in self._read.items()})
        outputs = self._node.step(inputs, act)
        wake_at_ns = wake_at_ns_of(self._node)  # read once per step, right after it
        self._held = (act, outputs, wake_at_ns)
        if self._on_step is not None:
            self._on_step(StepRecord(self.name, act, inputs, outputs, wake_at_ns))

    def commit(self) -> Commit:
        """Write the outputs held by the last `step`, stamped with its time, and report what was written.

        Raises ContractError if a request taken in that step got no reply, or the wake-up request is not after act.t_ns.
        """
        if self._held is None:
            raise RuntimeError(f"{self.name}: commit without a step")
        act, outputs, wake_at_ns = self._held
        self._held = None
        written: set[str] = set()
        self._replied = set()
        for port, write in self._write.items():
            if write(act.t_ns, getattr(outputs, port)):
                written.add(port)
        for port, open_ids in self._open.items():
            if open_ids:
                raise ContractError(f"{self.name}.{port}: requests {sorted(open_ids)} got no reply in the step that received them")
        if wake_at_ns is not None and wake_at_ns <= act.t_ns:
            raise ContractError(f"{self.name}: wake_at_ns() = {wake_at_ns} is not after the step time {act.t_ns}")
        return Commit(frozenset(written), frozenset(self._replied), wake_at_ns)

    # --- adapters between node values and endpoints ---

    def _state_input[M: Message](self, read: Callable[[], Any]) -> Callable[[], Latest[M]]:
        """Turn a State reader into a Latest reader: `changed` is true when the write count moved since the last step."""
        last = [0]

        def latest() -> Latest[M]:
            stored = read()
            if stored is None:
                return Latest(None, None, False)
            changed = stored.seq != last[0]
            last[0] = stored.seq
            return Latest(stored.value, stored.t_ns, changed)

        return latest

    def _requests(self, port: str, server: AbstractServer[Any, Any]) -> Callable[[], tuple[Incoming[Any], ...]]:
        """Take the new requests, and remember their ids: each must get a reply in this step."""

        def take() -> tuple[Incoming[Any], ...]:
            got = server.take()
            self._open[port] = frozenset(r.id for r in got)
            return got

        return take

    def _replies(self, server: AbstractServer[Any, Any]) -> Callable[[int, Any], bool]:
        """Send each Reply through the server, after checking it answers an open request of this step."""

        def write(t_ns: int, replies: tuple[Reply[Any], ...]) -> bool:
            for r in replies:
                for port, open_ids in self._open.items():
                    if r.to in open_ids:
                        self._open[port] = open_ids - {r.to}
                        break
                else:
                    raise ContractError(f"{self.name}: reply to {r.to}, which is not a request of this step (or was answered)")
                server.reply(t_ns, r.to, r.response)
                self._replied.add(r.to.client)
            return bool(replies)

        return write

    def _sends(self, port: str, client: AbstractClient[Any, Any]) -> Callable[[int, Any], bool]:
        """Send each Outgoing request through the client, after checking its seq increases."""

        def write(t_ns: int, requests: tuple[Outgoing[Any], ...]) -> bool:
            for r in requests:
                if r.seq <= self._last_seq.get(port, 0):
                    raise ContractError(f"{self.name}.{port}: seq {r.seq} does not increase (last {self._last_seq.get(port, 0)})")
                self._last_seq[port] = r.seq
                client.send(t_ns, r.seq, r.request)
            return bool(requests)

        return write


# --- adapters from one Outputs field to endpoint writes; each returns "something was written" ---


def _each(write: Callable[[int, Any], None]) -> Callable[[int, Any], bool]:
    """Stream output: write every message of the tuple, in order."""
    def write_all(t_ns: int, msgs: tuple[Any, ...]) -> bool:
        for m in msgs:
            write(t_ns, m)
        return bool(msgs)

    return write_all


def _optional(write: Callable[[int, Any], None]) -> Callable[[int, Any], bool]:
    """State output: None means "no change this step", so nothing is written."""
    def write_if(t_ns: int, value: object) -> bool:
        if value is None:
            return False
        write(t_ns, value)
        return True

    return write_if


def _event_set(write: Callable[[int, frozenset[int]], None]) -> Callable[[int, Any], bool]:
    """Event output: write the enum members as plain ints (the transport has no enum types)."""
    def write_ids(t_ns: int, ids: frozenset[IntEnum]) -> bool:
        if not ids:
            return False
        write(t_ns, frozenset(int(i) for i in ids))
        return True

    return write_ids


def _typed_events[E: IntEnum](take: Callable[[], frozenset[int]], enum: type[E]) -> Callable[[], frozenset[E]]:
    """Event input: turn the ints taken from the transport back into the port's enum."""
    return lambda: frozenset(enum(i) for i in take())

