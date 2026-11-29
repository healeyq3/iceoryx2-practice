"""Emergency brake (R-F-04): brake when an obstacle is too close, or the sensor goes silent.

Triggers: every ultrasonic sample (OnWrite), and a Deadline on the same input.
So the brake reacts at the sample's own time t_ns, with no period in between
(R-N-02: sample -> brake command within one sensor period).

- A sample below `threshold_m`: brake, and raise Alarm.OBSTACLE_TOO_CLOSE.
- No sample for `timeout_s` after one was seen: brake (fail-safe; distance NaN).
  Before the first sample the deadline is ignored: the sensor may still be
  starting, and Larry does not move before LEAVE_BASE.
The brake latches: clearing it is the operator's job (not modelled yet: roadmap step 16).
"""

import math
from dataclasses import dataclass, field
from typing import Annotated, final, override

from larry.core.clock import ns_from_s
from larry.messages import Alarm, BrakeCommand, Distance, Header
from larry.core.node import AbstractNode
from larry.core.ports import EventOut, StreamIn, StreamOut
from larry.core.registry import register
from larry.core.triggers import Activation, Deadline, OnWrite, Triggers


@final
@dataclass(frozen=True, slots=True)
class Inputs:
    distance: Annotated[tuple[Distance, ...], StreamIn(Distance, depth=4)]
    """Ultrasonic samples (m, forward) since the last step."""


@final
@dataclass(frozen=True, slots=True)
class Outputs:
    brake: Annotated[tuple[BrakeCommand, ...], StreamOut(BrakeCommand)] = ()
    """At most one command, in the step that engages the brake. Its distance is NaN on a sensor timeout."""
    alarms: Annotated[frozenset[Alarm], EventOut(Alarm)] = frozenset()
    """OBSTACLE_TOO_CLOSE when a sample engages the brake (not on a sensor timeout)."""


@final
@dataclass(frozen=True, slots=True)
class Params:
    """The params of `EmergencyBrake` (config sets them; frozen: `step` reads them only)."""

    threshold_m: float = 5.0
    """A sample nearer than this engages the brake (m)."""
    timeout_s: float = 0.25  # 2.5 periods of the 10 Hz ultrasonic sensor


@register("safety.emergency_brake")
@final
@dataclass(slots=True)
class EmergencyBrake(AbstractNode[Params, Inputs, Outputs]):
    """The emergency brake (R-F-04, R-N-02); the module docstring has the rules."""

    name: str = "emergency_brake"
    params: Params = field(default_factory=Params)
    seen: bool = field(default=False, init=False)
    """State: a sample has arrived. From then on a silent sensor engages the brake."""
    engaged: bool = field(default=False, init=False)
    """State, latched: once engaged, the node writes nothing more."""

    @override
    def triggers(self) -> Triggers:
        return (OnWrite("distance"), Deadline("distance", ns_from_s(self.params.timeout_s)))

    @override
    def step(self, inputs: Inputs, act: Activation, /) -> Outputs:
        was_seen = self.seen
        self.seen = self.seen or bool(inputs.distance)
        if self.engaged:
            return Outputs()
        close = [d.distance_m for d in inputs.distance if d.distance_m < self.params.threshold_m]
        if close:
            self.engaged = True
            return Outputs((BrakeCommand(Header(act.t_ns), True, close[0]),), frozenset({Alarm.OBSTACLE_TOO_CLOSE}))
        if act.missed("distance") and was_seen:
            self.engaged = True
            return Outputs((BrakeCommand(Header(act.t_ns), True, math.nan),))
        return Outputs()
