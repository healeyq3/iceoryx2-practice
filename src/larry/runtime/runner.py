"""The runner: one node, bound to one transport. One runner per process.

    runner = NodeRunner(instance, transport)
    runner.step(activation)      # read inputs, step the node, hold the outputs
    report = runner.commit()     # write the held outputs (stamped act.t), notify

Two phases, because the sim conductor needs them (larry.runtime.sim): every node of
a wave reads before any node of that wave writes. The real-time loop
(larry.runtime.realtime) calls step and commit back to back.

The runner owns the node's state between steps, turns transport data into the
Inputs dataclass and the Outputs dataclass into writes, and checks the port
contracts that types cannot (a server answers each request in the same step;
client sequence numbers increase; WakeAt is in the future).

`Commit` is what the conductor or the real-time loop needs to know after a commit, and nothing more:
which ports were written (for OnWrite and Deadline triggers downstream),
which clients got a reply, and the node's WakeAt request. Never the data.
"""

from collections.abc import Callable
from dataclasses import dataclass
from enum import IntEnum
from typing import Any, final

from larry.core.clock import Time
from larry.system.graph import Instance
from larry.core.message import Message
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
    wake_at_field,
)
from larry.runtime.transport import AbstractClient, AbstractServer, AbstractTransport
from larry.core.triggers import Activation


class ContractError(RuntimeError):
    """A node broke a port contract that its types could not express."""


@final
@dataclass(frozen=True, slots=True)
class Commit:
    written: frozenset[str]
    """Output ports written in this commit."""
    replied_to: frozenset[str]
    """Clients (instance names) that got a reply."""
    wake_at: Time | None


@final
@dataclass(frozen=True, slots=True)
class StepRecord:
    """Exactly what one step saw and produced (for logs, recording and replay)."""

    node: str
    act: Activation
    inputs: Any
    outputs: Any


type OnStep = Callable[[StepRecord], None]


def each_step(hooks: list[OnStep]) -> OnStep:
    """One OnStep that calls every hook in order (printer, tracer, recorder, ...)."""

    def call(r: StepRecord) -> None:
        for h in hooks:
            h(r)

    return call


@final
class NodeRunner:
    __slots__ = ("instance", "_read", "_write", "_wake_field", "_state", "_held", "_on_step", "_open", "_replied", "_last_seq")

    def __init__(self, instance: Instance, transport: AbstractTransport, on_step: OnStep | None = None) -> None:
        self.instance = instance
        self._read: dict[str, Callable[[], object]] = {}
        self._write: dict[str, Callable[[Time, Any], bool]] = {}
        self._wake_field = wake_at_field(instance.node.outputs)
        self._state: object = None
        self._held: tuple[Activation, Any] | None = None
        self._on_step = on_step
        self._open: dict[str, frozenset[Any]] = {}  # server port -> request ids taken this step
        self._replied: set[str] = set()  # clients answered in this commit
        self._last_seq: dict[str, int] = {}  # client port -> last seq sent
        servers: dict[str, AbstractServer[Any, Any]] = {}
        clients: dict[str, AbstractClient[Any, Any]] = {}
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
        for port, spec in instance.inputs.items():
            if isinstance(spec, ReplyIn):
                self._read[port] = clients[instance.service(port)].take

    @property
    def name(self) -> str:
        return self.instance.name

    def start(self) -> None:
        self._state = self.instance.node.init()

    def step(self, act: Activation) -> None:
        if self._held is not None:
            raise RuntimeError(f"{self.name}: step before the previous step was committed")
        node = self.instance.node
        inputs = node.inputs(**{port: read() for port, read in self._read.items()})
        self._state, outputs = node.step(self._state, inputs, act)
        self._held = (act, outputs)
        if self._on_step is not None:
            self._on_step(StepRecord(self.name, act, inputs, outputs))

    def commit(self) -> Commit:
        if self._held is None:
            raise RuntimeError(f"{self.name}: commit without a step")
        act, outputs = self._held
        self._held = None
        written: set[str] = set()
        self._replied = set()
        for port, write in self._write.items():
            if write(act.t, getattr(outputs, port)):
                written.add(port)
        for port, open_ids in self._open.items():
            if open_ids:
                raise ContractError(f"{self.name}.{port}: requests {sorted(open_ids)} got no reply in the step that received them")
        wake: Time | None = getattr(outputs, self._wake_field) if self._wake_field else None
        if wake is not None and wake <= act.t:
            raise ContractError(f"{self.name}: WakeAt {wake} is not after the step time {act.t}")
        return Commit(frozenset(written), frozenset(self._replied), wake)

    # --- adapters between node values and endpoints ---

    def _state_input[T: Message](self, read: Callable[[], Any]) -> Callable[[], Latest[T]]:
        last = [0]

        def latest() -> Latest[T]:
            stored = read()
            if stored is None:
                return Latest(None, None, False)
            changed = stored.seq != last[0]
            last[0] = stored.seq
            return Latest(stored.value, stored.t, changed)

        return latest

    def _requests(self, port: str, server: AbstractServer[Any, Any]) -> Callable[[], tuple[Incoming[Any], ...]]:
        def take() -> tuple[Incoming[Any], ...]:
            got = server.take()
            self._open[port] = frozenset(r.id for r in got)
            return got

        return take

    def _replies(self, server: AbstractServer[Any, Any]) -> Callable[[Time, Any], bool]:
        def write(t: Time, replies: tuple[Reply[Any], ...]) -> bool:
            for r in replies:
                for port, open_ids in self._open.items():
                    if r.to in open_ids:
                        self._open[port] = open_ids - {r.to}
                        break
                else:
                    raise ContractError(f"{self.name}: reply to {r.to}, which is not a request of this step (or was answered)")
                server.reply(t, r.to, r.response)
                self._replied.add(r.to.client)
            return bool(replies)

        return write

    def _sends(self, port: str, client: AbstractClient[Any, Any]) -> Callable[[Time, Any], bool]:
        def write(t: Time, requests: tuple[Outgoing[Any], ...]) -> bool:
            for r in requests:
                if r.seq <= self._last_seq.get(port, 0):
                    raise ContractError(f"{self.name}.{port}: seq {r.seq} does not increase (last {self._last_seq.get(port, 0)})")
                self._last_seq[port] = r.seq
                client.send(t, r.seq, r.request)
            return bool(requests)

        return write


def _each(write: Callable[[Time, Any], None]) -> Callable[[Time, Any], bool]:
    def write_all(t: Time, msgs: tuple[Any, ...]) -> bool:
        for m in msgs:
            write(t, m)
        return bool(msgs)

    return write_all


def _optional(write: Callable[[Time, Any], None]) -> Callable[[Time, Any], bool]:
    def write_if(t: Time, value: object) -> bool:
        if value is None:
            return False
        write(t, value)
        return True

    return write_if


def _event_set(write: Callable[[Time, frozenset[int]], None]) -> Callable[[Time, Any], bool]:
    def write_ids(t: Time, ids: frozenset[IntEnum]) -> bool:
        if not ids:
            return False
        write(t, frozenset(int(i) for i in ids))
        return True

    return write_ids


def _typed_events[E: IntEnum](take: Callable[[], frozenset[int]], enum: type[E]) -> Callable[[], frozenset[E]]:
    return lambda: frozenset(enum(i) for i in take())

