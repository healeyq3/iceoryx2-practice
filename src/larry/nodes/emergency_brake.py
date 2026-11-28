"""Emergency brake node (iceoryx2 book: event-driven-communication page).

On OBSTACLE_TOO_CLOSE (port `alarms`), look at the last few distance samples (iceoryx2 book:
`perform_break(last_samples)`) and latch the brake if any is below threshold.
Emits one BrakeCommand when it engages; later the control-unit bridge forwards
it (R-F-04). Releasing the brake is out of scope for now.
"""

from dataclasses import dataclass
from typing import Annotated, final, override

from larry.clock import Time
from larry.messages import BrakeCommand, Distance, DistanceEvent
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
    name: str = "emergency_brake"

    @override
    def init(self) -> State:
        return State()

    @override
    def step(self, state: State, inputs: Inputs, _t: Time, /) -> tuple[State, Outputs]:
        if state.engaged or DistanceEvent.OBSTACLE_TOO_CLOSE not in inputs.alarms or not inputs.distance:
            return state, Outputs()
        nearest = min(d.distance_in_meters for d in inputs.distance[-LAST_SAMPLES:])
        if nearest >= self.threshold_m:
            return state, Outputs()
        return State(engaged=True), Outputs(brake=(BrakeCommand(engaged=True, distance_in_meters=nearest),))
