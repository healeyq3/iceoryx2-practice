"""Ultrasonic sensor node (iceoryx2 book: publish-subscribe + event-driven pages).

Publishes a Distance every tick on port `distance`, and signals
OBSTACLE_TOO_CLOSE on port `alarms` when the reading is below threshold.

The measurement is a scripted stand-in until the sim world exists (step 4):
an obstacle approaching at 2 m/s from 20 m, plus seeded noise. It is a pure
function of (time since start, seed), so runs reproduce exactly.
"""

import random
from dataclasses import dataclass, field
from typing import Annotated

from larry.clock import NS_PER_S, Time
from larry.messages import Distance, DistanceEvent
from larry.ports import EventOut, StreamOut
from larry.registry import register

START_M = 20.0
APPROACH_M_PER_S = 2.0
FLOOR_M = 0.3
NOISE_M = 0.05


@dataclass(frozen=True)
class Inputs:
    pass  # a sensor driver reads hardware, not the bus


@dataclass(frozen=True)
class Outputs:
    distance: Annotated[tuple[Distance, ...], StreamOut(Distance)] = ()
    alarms: Annotated[tuple[DistanceEvent, ...], EventOut(DistanceEvent)] = ()


type State = Time | None  # time of the first tick; None before it


def measure(elapsed: Time, seed: int) -> float:
    rng = random.Random(seed * 1_000_003 + elapsed)  # deterministic per (seed, time)
    true_m = max(FLOOR_M, START_M - APPROACH_M_PER_S * elapsed / NS_PER_S)
    return true_m + rng.gauss(0.0, NOISE_M)


@register("sensor.ultrasonic.scripted")
@dataclass(frozen=True)
class UltrasonicSensor:
    seed: int = 0
    threshold_m: float = 5.0
    name: str = "ultrasonic_sensor"
    inputs: type[Inputs] = field(default=Inputs, init=False, repr=False)
    outputs: type[Outputs] = field(default=Outputs, init=False, repr=False)

    def init(self) -> State:
        return None

    def step(self, state: State, _inputs: Inputs, t: Time, /) -> tuple[State, Outputs]:
        start = t if state is None else state
        d = measure(t - start, self.seed)
        alarms = (DistanceEvent.OBSTACLE_TOO_CLOSE,) if d < self.threshold_m else ()
        return start, Outputs(distance=(Distance(distance_in_meters=d, some_other_property=42.0),), alarms=alarms)
