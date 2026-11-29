"""Small nodes that exercise one semantic each. Test-only (kinds "test.*")."""

import math
import dataclasses
from dataclasses import dataclass, field
from typing import Annotated, Any, final, override

from larry.core.clock import Time
from larry.messages import Alarm, BrakeCommand, CommandResult, CommandVerdict, Distance, Header, Mission, OperatorCommand
from larry.core.node import AbstractNode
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
    Response,
    StateIn,
    StateOut,
    StreamIn,
    StreamOut,
    WakeAt,
)
from larry.core.registry import register
from larry.system.graph import Instance
from larry.core.triggers import Activation, Deadline, Every, OnWrite, Triggers

MS = 1_000_000


def distance(t: Time, m: float) -> Distance:
    return Distance(Header(t), m)


def instance(node_type: type[AbstractNode[Any, Any]], wiring: dict[str, str], **params: Any) -> Instance:
    """An Instance for a test graph; the name is `params["name"]`, else the class's default name."""
    default = next(f.default for f in dataclasses.fields(node_type) if f.name == "name")  # pyright: ignore[reportArgumentType]
    name = str(params.pop("name", default))
    return Instance(name, node_type, params, wiring)


# --- a periodic sensor and a data-triggered brake ------------------------------------


@final
@dataclass(frozen=True, slots=True)
class NoInputs:
    pass


@final
@dataclass(frozen=True, slots=True)
class SensorOut:
    distance: Annotated[tuple[Distance, ...], StreamOut(Distance)] = ()


@register("test.sensor")
@final
@dataclass(slots=True)
class Sensor(AbstractNode[NoInputs, SensorOut]):
    """Every period: distance = start_m - k * step_m (k counts its ticks)."""

    period_ns: int = 100 * MS
    start_m: float = 10.0
    step_m: float = 1.0
    name: str = "sensor"
    ticks: int = field(default=0, init=False)

    @override
    def triggers(self) -> Triggers:
        return (Every(self.period_ns),)

    @override
    def step(self, _inputs: NoInputs, act: Activation, /) -> SensorOut:
        if not act.ticked():
            return SensorOut()
        out = SensorOut((distance(act.t, self.start_m - self.ticks * self.step_m),))
        self.ticks += 1
        return out


@final
@dataclass(frozen=True, slots=True)
class BrakeIn:
    distance: Annotated[tuple[Distance, ...], StreamIn(Distance, depth=3)]


@final
@dataclass(frozen=True, slots=True)
class BrakeOut:
    brake: Annotated[tuple[BrakeCommand, ...], StreamOut(BrakeCommand)] = ()
    alarms: Annotated[frozenset[Alarm], EventOut(Alarm)] = frozenset()


@register("test.brake")
@final
@dataclass(slots=True)
class Brake(AbstractNode[BrakeIn, BrakeOut]):
    """Engage once when distance < threshold, or when distance stops coming."""

    threshold_m: float = 5.0
    timeout_ns: int = 250 * MS
    name: str = "brake"
    engaged: bool = field(default=False, init=False)

    @override
    def triggers(self) -> Triggers:
        return (OnWrite("distance"), Deadline("distance", self.timeout_ns))

    @override
    def step(self, inputs: BrakeIn, act: Activation, /) -> BrakeOut:
        if self.engaged:
            return BrakeOut()
        if act.missed("distance"):
            self.engaged = True
            return BrakeOut((BrakeCommand(Header(act.t), True, math.nan),))
        close = [d for d in inputs.distance if d.distance_m < self.threshold_m]
        if close:
            self.engaged = True
            return BrakeOut((BrakeCommand(Header(act.t), True, close[0].distance_m),), frozenset({Alarm.OBSTACLE_TOO_CLOSE}))
        return BrakeOut()


# --- state ----------------------------------------------------------------------------------


@final
@dataclass(frozen=True, slots=True)
class PhaseOut:
    mission: Annotated[Mission | None, StateOut(Mission)] = None


@register("test.phases")
@final
@dataclass(slots=True)
class Phases(AbstractNode[NoInputs, PhaseOut]):
    """Writes Mission.phase = k on every `write_every`-th tick only."""

    period_ns: int = 100 * MS
    write_every: int = 2
    name: str = "phases"
    ticks: int = field(default=0, init=False)

    @override
    def triggers(self) -> Triggers:
        return (Every(self.period_ns),)

    @override
    def step(self, _inputs: NoInputs, act: Activation, /) -> PhaseOut:
        if not act.ticked():
            return PhaseOut()
        self.ticks += 1
        if self.ticks % self.write_every:
            return PhaseOut()
        return PhaseOut(Mission(Header(act.t), self.ticks // self.write_every))


@final
@dataclass(frozen=True, slots=True)
class WatchIn:
    mission: Annotated[Latest[Mission], StateIn(Mission)]


@final
@dataclass(frozen=True, slots=True)
class Nothing:
    pass


@register("test.watch")
@final
@dataclass(frozen=True, slots=True)
class Watch(AbstractNode[WatchIn, Nothing]):
    """Reads the state on its own period (no OnWrite): sees `changed` only when it changed."""

    period_ns: int = 100 * MS
    on_write: bool = False
    name: str = "watch"

    @override
    def triggers(self) -> Triggers:
        return (OnWrite("mission"),) if self.on_write else (Every(self.period_ns),)

    @override
    def step(self, _inputs: WatchIn, _act: Activation, /) -> Nothing:
        return Nothing()


# --- events -----------------------------------------------------------------------------------


@final
@dataclass(frozen=True, slots=True)
class AlarmIn:
    alarms: Annotated[frozenset[Alarm], EventIn(Alarm)]


@register("test.alarm_log")
@final
@dataclass(frozen=True, slots=True)
class AlarmLog(AbstractNode[AlarmIn, Nothing]):
    name: str = "alarm_log"

    @override
    def triggers(self) -> Triggers:
        return (OnWrite("alarms"),)

    @override
    def step(self, _inputs: AlarmIn, _act: Activation, /) -> Nothing:
        return Nothing()


@final
@dataclass(frozen=True, slots=True)
class RaiseOut:
    alarms: Annotated[frozenset[Alarm], EventOut(Alarm)] = frozenset()


@register("test.raiser")
@final
@dataclass(frozen=True, slots=True)
class Raiser(AbstractNode[NoInputs, RaiseOut]):
    """Raises `alarm` on every tick."""

    period_ns: int = 100 * MS
    alarm: int = 2
    name: str = "raiser"

    @override
    def triggers(self) -> Triggers:
        return (Every(self.period_ns),)

    @override
    def step(self, _inputs: NoInputs, act: Activation, /) -> RaiseOut:
        return RaiseOut(frozenset({Alarm(self.alarm)}) if act.ticked() else frozenset())


# --- a zero-delay loop ---------------------------------------------------------------------


@final
@dataclass(frozen=True, slots=True)
class EchoIn:
    inp: Annotated[tuple[Distance, ...], StreamIn(Distance)]


@final
@dataclass(frozen=True, slots=True)
class EchoOut:
    out: Annotated[tuple[Distance, ...], StreamOut(Distance)] = ()


@register("test.echo")
@final
@dataclass(frozen=True, slots=True)
class Echo(AbstractNode[EchoIn, EchoOut]):
    """Writes on every step, also at the start: two of them in a ring never leave t0."""

    name: str = "echo"

    @override
    def triggers(self) -> Triggers:
        return (OnWrite("inp"),)

    @override
    def step(self, _inputs: EchoIn, act: Activation, /) -> EchoOut:
        return EchoOut((distance(act.t, 1.0),))


# --- request-response -------------------------------------------------------------------------


@final
@dataclass(frozen=True, slots=True)
class ClientIn:
    verdicts: Annotated[tuple[Response[CommandVerdict], ...], ReplyIn(CommandVerdict)]


@final
@dataclass(frozen=True, slots=True)
class ClientOut:
    commands: Annotated[tuple[Outgoing[OperatorCommand], ...], RequestOut(OperatorCommand, CommandVerdict)] = ()


@register("test.client")
@final
@dataclass(slots=True)
class Client(AbstractNode[ClientIn, ClientOut]):
    """Sends command k (kind = k % 2) every period; steps again on each reply."""

    period_ns: int = 100 * MS
    name: str = "client"
    sent: int = field(default=0, init=False)

    @override
    def triggers(self) -> Triggers:
        return (Every(self.period_ns), OnWrite("verdicts"))

    @override
    def step(self, _inputs: ClientIn, act: Activation, /) -> ClientOut:
        if not act.ticked():
            return ClientOut()
        self.sent += 1
        k = self.sent
        return ClientOut((Outgoing(k, OperatorCommand(Header(act.t), k, k % 2)),))


@final
@dataclass(frozen=True, slots=True)
class ServerIn:
    commands: Annotated[tuple[Incoming[OperatorCommand], ...], RequestIn(OperatorCommand, CommandVerdict)]


@final
@dataclass(frozen=True, slots=True)
class ServerOut:
    verdicts: Annotated[tuple[Reply[CommandVerdict], ...], ReplyOut(CommandVerdict)] = ()


@register("test.server")
@final
@dataclass(frozen=True, slots=True)
class Server(AbstractNode[ServerIn, ServerOut]):
    """Accepts even kinds, rejects odd ones. `forget` drops replies (a contract error)."""

    forget: bool = False
    name: str = "server"

    @override
    def triggers(self) -> Triggers:
        return (OnWrite("commands"),)

    @override
    def step(self, inputs: ServerIn, act: Activation, /) -> ServerOut:
        if self.forget:
            return ServerOut()
        replies = tuple(
            Reply(
                r.id,
                CommandVerdict(
                    Header(act.t),
                    r.request.command_id,
                    CommandResult.ACCEPTED if r.request.kind % 2 == 0 else CommandResult.DENIED,
                ),
            )
            for r in inputs.commands
        )
        return ServerOut(replies)


# --- wakeups ---------------------------------------------------------------------------------


@final
@dataclass(frozen=True, slots=True)
class WakeOut:
    wake: Annotated[Time | None, WakeAt()] = None


@register("test.waker")
@final
@dataclass(slots=True)
class Waker(AbstractNode[NoInputs, WakeOut]):
    """Asks to be woken after 1, 2, 3, ... times `base_ns` (no periodic trigger)."""

    base_ns: int = 10 * MS
    name: str = "waker"
    steps: int = field(default=0, init=False)

    @override
    def triggers(self) -> Triggers:
        return ()

    @override
    def step(self, _inputs: NoInputs, act: Activation, /) -> WakeOut:
        self.steps += 1
        return WakeOut(act.t + self.steps * self.base_ns)
