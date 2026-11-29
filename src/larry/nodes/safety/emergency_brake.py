"""Emergency brake (R-F-04): brake when an obstacle is too close, or the sensor goes silent.

Triggers: every ultrasonic sample (OnWrite), and a Deadline on the same input.
So the brake reacts at the sample's own time t, with no period in between
(R-N-02: sample -> brake command within one sensor period).

- A sample below `threshold_m`: brake, and raise Alarm.OBSTACLE_TOO_CLOSE.
- No sample for `timeout_s` after one was seen: brake (fail-safe; distance NaN).
  Before the first sample the deadline is ignored: the sensor may still be
  starting, and Larry does not move before LEAVE_BASE.
The brake latches: clearing it is the operator's job (not modelled yet: roadmap step 16).
"""

import math
from dataclasses import dataclass
from typing import Annotated, final, override

from larry.core.clock import seconds
from larry.messages import Alarm, BrakeCommand, Distance, Header
from larry.core.node import AbstractNode
from larry.core.ports import EventOut, StreamIn, StreamOut
from larry.core.registry import register
from larry.core.triggers import Activation, Deadline, OnWrite, Triggers


@final
@dataclass(frozen=True, slots=True)
class Inputs:
    distance: Annotated[tuple[Distance, ...], StreamIn(Distance, depth=4)]


@final
@dataclass(frozen=True, slots=True)
class Outputs:
    brake: Annotated[tuple[BrakeCommand, ...], StreamOut(BrakeCommand)] = ()
    alarms: Annotated[frozenset[Alarm], EventOut(Alarm)] = frozenset()


@final
@dataclass(frozen=True, slots=True)
class BrakeState:
    seen: bool = False
    engaged: bool = False


@register("safety.emergency_brake")
@final
@dataclass(frozen=True, slots=True)
class EmergencyBrake(AbstractNode[BrakeState, Inputs, Outputs]):
    threshold_m: float = 5.0
    timeout_s: float = 0.25  # 2.5 periods of the 10 Hz ultrasonic sensor
    name: str = "emergency_brake"

    @override
    def init(self) -> BrakeState:
        return BrakeState()

    @override
    def triggers(self) -> Triggers:
        return (OnWrite("distance"), Deadline("distance", seconds(self.timeout_s)))

    @override
    def step(self, state: BrakeState, inputs: Inputs, act: Activation, /) -> tuple[BrakeState, Outputs]:
        seen = state.seen or bool(inputs.distance)
        if state.engaged:
            return BrakeState(seen, True), Outputs()
        close = [d.distance_m for d in inputs.distance if d.distance_m < self.threshold_m]
        if close:
            brake = BrakeCommand(Header(act.t), True, close[0])
            return BrakeState(seen, True), Outputs((brake,), frozenset({Alarm.OBSTACLE_TOO_CLOSE}))
        if act.missed("distance") and state.seen:
            return BrakeState(seen, True), Outputs((BrakeCommand(Header(act.t), True, math.nan),))
        return BrakeState(seen, False), Outputs()
