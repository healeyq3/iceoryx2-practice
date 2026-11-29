"""Small nodes that exercise one semantic each. Test-only (kinds "test.*")."""

import math
from dataclasses import dataclass
from typing import Annotated, final, override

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
from larry.core.triggers import Activation, Deadline, Every, OnWrite, Triggers

MS = 1_000_000


def distance(t: Time, m: float) -> Distance:
    return Distance(Header(t), m)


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
@dataclass(frozen=True, slots=True)
class Sensor(AbstractNode[int, NoInputs, SensorOut]):
    """Every period: distance = start_m - k * step_m (k counts its ticks)."""

    period_ns: int = 100 * MS
    start_m: float = 10.0
    step_m: float = 1.0
    name: str = "sensor"

    @override
    def init(self) -> int:
        return 0

    @override
    def triggers(self) -> Triggers:
        return (Every(self.period_ns),)

    @override
    def step(self, state: int, _inputs: NoInputs, act: Activation, /) -> tuple[int, SensorOut]:
        if not act.ticked():
            return state, SensorOut()
        return state + 1, SensorOut((distance(act.t, self.start_m - state * self.step_m),))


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
@dataclass(frozen=True, slots=True)
class Brake(AbstractNode[bool, BrakeIn, BrakeOut]):
    """Engage once when distance < threshold, or when distance stops coming."""

    threshold_m: float = 5.0
    timeout_ns: int = 250 * MS
    name: str = "brake"

    @override
    def init(self) -> bool:
        return False

    @override
    def triggers(self) -> Triggers:
        return (OnWrite("distance"), Deadline("distance", self.timeout_ns))

    @override
    def step(self, state: bool, inputs: BrakeIn, act: Activation, /) -> tuple[bool, BrakeOut]:
        if state:
            return state, BrakeOut()
        if act.missed("distance"):
            return True, BrakeOut((BrakeCommand(Header(act.t), True, math.nan),))
        close = [d for d in inputs.distance if d.distance_m < self.threshold_m]
        if close:
            return True, BrakeOut((BrakeCommand(Header(act.t), True, close[0].distance_m),), frozenset({Alarm.OBSTACLE_TOO_CLOSE}))
        return state, BrakeOut()


# --- state ----------------------------------------------------------------------------------


@final
@dataclass(frozen=True, slots=True)
class PhaseOut:
    mission: Annotated[Mission | None, StateOut(Mission)] = None


@register("test.phases")
@final
@dataclass(frozen=True, slots=True)
class Phases(AbstractNode[int, NoInputs, PhaseOut]):
    """Writes Mission.phase = k on every `write_every`-th tick only."""

    period_ns: int = 100 * MS
    write_every: int = 2
    name: str = "phases"

    @override
    def init(self) -> int:
        return 0

    @override
    def triggers(self) -> Triggers:
        return (Every(self.period_ns),)

    @override
    def step(self, state: int, _inputs: NoInputs, act: Activation, /) -> tuple[int, PhaseOut]:
        if not act.ticked():
            return state, PhaseOut()
        k = state + 1
        if k % self.write_every:
            return k, PhaseOut()
        return k, PhaseOut(Mission(Header(act.t), k // self.write_every))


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
class Watch(AbstractNode[None, WatchIn, Nothing]):
    """Reads the state on its own period (no OnWrite): sees `changed` only when it changed."""

    period_ns: int = 100 * MS
    on_write: bool = False
    name: str = "watch"

    @override
    def init(self) -> None:
        return None

    @override
    def triggers(self) -> Triggers:
        return (OnWrite("mission"),) if self.on_write else (Every(self.period_ns),)

    @override
    def step(self, state: None, _inputs: WatchIn, _act: Activation, /) -> tuple[None, Nothing]:
        return state, Nothing()


# --- events -----------------------------------------------------------------------------------


@final
@dataclass(frozen=True, slots=True)
class AlarmIn:
    alarms: Annotated[frozenset[Alarm], EventIn(Alarm)]


@register("test.alarm_log")
@final
@dataclass(frozen=True, slots=True)
class AlarmLog(AbstractNode[None, AlarmIn, Nothing]):
    name: str = "alarm_log"

    @override
    def init(self) -> None:
        return None

    @override
    def triggers(self) -> Triggers:
        return (OnWrite("alarms"),)

    @override
    def step(self, state: None, _inputs: AlarmIn, _act: Activation, /) -> tuple[None, Nothing]:
        return state, Nothing()


@final
@dataclass(frozen=True, slots=True)
class RaiseOut:
    alarms: Annotated[frozenset[Alarm], EventOut(Alarm)] = frozenset()


@register("test.raiser")
@final
@dataclass(frozen=True, slots=True)
class Raiser(AbstractNode[None, NoInputs, RaiseOut]):
    """Raises `alarm` on every tick."""

    period_ns: int = 100 * MS
    alarm: int = 2
    name: str = "raiser"

    @override
    def init(self) -> None:
        return None

    @override
    def triggers(self) -> Triggers:
        return (Every(self.period_ns),)

    @override
    def step(self, state: None, _inputs: NoInputs, act: Activation, /) -> tuple[None, RaiseOut]:
        return state, RaiseOut(frozenset({Alarm(self.alarm)}) if act.ticked() else frozenset())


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
class Echo(AbstractNode[None, EchoIn, EchoOut]):
    """Writes on every step, also at the start: two of them in a ring never leave t0."""

    name: str = "echo"

    @override
    def init(self) -> None:
        return None

    @override
    def triggers(self) -> Triggers:
        return (OnWrite("inp"),)

    @override
    def step(self, state: None, _inputs: EchoIn, act: Activation, /) -> tuple[None, EchoOut]:
        return state, EchoOut((distance(act.t, 1.0),))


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
@dataclass(frozen=True, slots=True)
class Client(AbstractNode[int, ClientIn, ClientOut]):
    """Sends command k (kind = k % 2) every period; steps again on each reply."""

    period_ns: int = 100 * MS
    name: str = "client"

    @override
    def init(self) -> int:
        return 0

    @override
    def triggers(self) -> Triggers:
        return (Every(self.period_ns), OnWrite("verdicts"))

    @override
    def step(self, state: int, _inputs: ClientIn, act: Activation, /) -> tuple[int, ClientOut]:
        if not act.ticked():
            return state, ClientOut()
        k = state + 1
        return k, ClientOut((Outgoing(k, OperatorCommand(Header(act.t), k, k % 2)),))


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
class Server(AbstractNode[None, ServerIn, ServerOut]):
    """Accepts even kinds, rejects odd ones. `forget` drops replies (a contract error)."""

    forget: bool = False
    name: str = "server"

    @override
    def init(self) -> None:
        return None

    @override
    def triggers(self) -> Triggers:
        return (OnWrite("commands"),)

    @override
    def step(self, state: None, inputs: ServerIn, act: Activation, /) -> tuple[None, ServerOut]:
        if self.forget:
            return state, ServerOut()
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
        return state, ServerOut(replies)


# --- wakeups ---------------------------------------------------------------------------------


@final
@dataclass(frozen=True, slots=True)
class WakeOut:
    wake: Annotated[Time | None, WakeAt()] = None


@register("test.waker")
@final
@dataclass(frozen=True, slots=True)
class Waker(AbstractNode[int, NoInputs, WakeOut]):
    """Asks to be woken after 1, 2, 3, ... times `base_ns` (no periodic trigger)."""

    base_ns: int = 10 * MS
    name: str = "waker"

    @override
    def init(self) -> int:
        return 0

    @override
    def triggers(self) -> Triggers:
        return ()

    @override
    def step(self, state: int, _inputs: NoInputs, act: Activation, /) -> tuple[int, WakeOut]:
        k = state + 1
        return k, WakeOut(act.t + k * self.base_ns)
