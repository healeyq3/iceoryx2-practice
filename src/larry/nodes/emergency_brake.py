"""Emergency brake node (tutorial: event-driven-communication page).

On OBSTACLE_TOO_CLOSE, look at the last few distance samples (tutorial:
`perform_break(last_samples)`) and latch the brake if any is below threshold.
Emits one BrakeCommand when it engages; later the control-unit bridge forwards
it (R-F-04). Releasing the brake is out of scope for now.
"""

from dataclasses import dataclass, field
from typing import Annotated

from larry.clock import Time
from larry.messages import OBSTACLE_TOO_CLOSE, BrakeCommand, Distance
from larry.nodes.ultrasonic_sensor import SERVICE as DISTANCE_SERVICE
from larry.nodes.ultrasonic_sensor import THRESHOLD_M
from larry.ports import EventIn, StreamIn, StreamOut

BRAKE_SERVICE = "emergency_brake"
LAST_SAMPLES = 3


@dataclass(frozen=True)
class Inputs:
    distance: Annotated[tuple[Distance, ...], StreamIn(DISTANCE_SERVICE, Distance, depth=LAST_SAMPLES)]
    too_close: Annotated[tuple[int, ...], EventIn(DISTANCE_SERVICE)]


@dataclass(frozen=True)
class Outputs:
    brake: Annotated[tuple[BrakeCommand, ...], StreamOut(BRAKE_SERVICE, BrakeCommand)] = ()


@dataclass(frozen=True)
class State:
    engaged: bool = False


@dataclass(frozen=True)
class EmergencyBrake:
    name: str = "emergency_brake"
    inputs: type[Inputs] = field(default=Inputs, init=False, repr=False)
    outputs: type[Outputs] = field(default=Outputs, init=False, repr=False)

    def init(self) -> State:
        return State()

    def step(self, state: State, inputs: Inputs, t: Time) -> tuple[State, Outputs]:
        del t
        if state.engaged or OBSTACLE_TOO_CLOSE not in inputs.too_close or not inputs.distance:
            return state, Outputs()
        nearest = min(d.distance_in_meters for d in inputs.distance[-LAST_SAMPLES:])
        if nearest >= THRESHOLD_M:
            return state, Outputs()
        return State(engaged=True), Outputs(brake=(BrakeCommand(engaged=True, distance_in_meters=nearest),))
