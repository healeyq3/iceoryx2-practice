"""Emergency brake node (iceoryx2 book: event-driven-communication page).

On OBSTACLE_TOO_CLOSE (port `alarms`), look at the last few distance samples (iceoryx2 book:
`perform_break(last_samples)`) and latch the brake if any is below threshold.
Emits one BrakeCommand when it engages; the control unit (or the control-unit
bridge) forwards and latches it (R-F-04). Releasing the brake is out of scope
for now.

Stale samples are ignored (E-12): a sample whose `header.stamp_ns` is more than
`max_age_s` older than the tick time `t` says nothing about the obstacle now.
If the sensor stalls, the brake stops acting on its last readings. (Samples
stamped slightly *after* `t` are accepted: in a free-running run the brake's
tick can start a little late and read a sample taken since.)
"""

from dataclasses import dataclass
from typing import Annotated, final, override

from larry.clock import NS_PER_S, Time
from larry.messages import BrakeCommand, Distance, DistanceEvent, Header
from larry.node import AbstractNode
from larry.ports import EventIn, StreamIn, StreamOut
from larry.registry import register

LAST_SAMPLES = 3


@dataclass(frozen=True)
class Inputs:
    distance: Annotated[tuple[Distance, ...], StreamIn(Distance, depth=LAST_SAMPLES)]
    alarms: Annotated[tuple[DistanceEvent, ...], EventIn(DistanceEvent)]


@dataclass(frozen=True)
class Outputs:
    brake: Annotated[tuple[BrakeCommand, ...], StreamOut(BrakeCommand)] = ()


@dataclass(frozen=True)
class State:
    engaged: bool = False


@register("safety.emergency_brake")
@final
@dataclass(frozen=True, slots=True)
class EmergencyBrake(AbstractNode[State, Inputs, Outputs]):
    threshold_m: float = 5.0
    max_age_s: float = 0.25  # 2.5 sensor periods at 10 Hz
    name: str = "emergency_brake"

    @override
    def init(self) -> State:
        return State()

    @override
    def step(self, state: State, inputs: Inputs, t: Time, /) -> tuple[State, Outputs]:
        fresh = [d for d in inputs.distance[-LAST_SAMPLES:] if self.is_fresh(d, t)]
        if state.engaged or DistanceEvent.OBSTACLE_TOO_CLOSE not in inputs.alarms or not fresh:
            return state, Outputs()
        nearest = min(d.distance_in_meters for d in fresh)
        if nearest >= self.threshold_m:
            return state, Outputs()
        cmd = BrakeCommand(header=Header(stamp_ns=t), engaged=True, distance_in_meters=nearest)
        return State(engaged=True), Outputs(brake=(cmd,))

    def is_fresh(self, sample: Distance, t: Time) -> bool:
        return t - sample.header.stamp_ns <= self.max_age_s * NS_PER_S
