"""Obstacle fusion: one obstacle picture from the ultrasonic and the lidar (about-larry.md §3).

Both inputs are sensor-pipeline outputs: the distance to the nearest obstacle
ahead (+x). `inf` means "nothing in range". The fused distance is the nearest
reading over the sources that are fresh (sample age <= `max_age_s` at tick
`t`, E-12): a conservative minimum. `sources` says which sources contributed.
With no fresh source the distance is NaN: unknown, not "clear".

Publishes every tick. The emergency brake does not read this: it stays on the
direct ultrasonic path, one hop shorter (R-N-02, E-04).
"""

import math
from dataclasses import dataclass
from typing import Annotated, final, override

from larry.clock import NS_PER_S, Time
from larry.messages import Distance, Header, Obstacle
from larry.node import AbstractNode
from larry.ports import StreamIn, StreamOut
from larry.registry import register

ULTRASONIC = 1
LIDAR = 2


def fuse(readings: list[tuple[int, Distance | None]], t: Time, max_age: int) -> Obstacle:
    """`readings`: (source bit, latest sample or None) per source."""
    fresh = [(bit, d) for bit, d in readings if d is not None and t - d.header.stamp_ns <= max_age]
    if not fresh:
        return Obstacle(header=Header(stamp_ns=t), distance_in_meters=math.nan, sources=0)
    return Obstacle(
        header=Header(stamp_ns=min(d.header.stamp_ns for _, d in fresh)),
        distance_in_meters=min(d.distance_in_meters for _, d in fresh),
        sources=sum(bit for bit, _ in fresh),
    )


@dataclass(frozen=True)
class Inputs:
    ultrasonic: Annotated[tuple[Distance, ...], StreamIn(Distance)]
    lidar: Annotated[tuple[Distance, ...], StreamIn(Distance)]


@dataclass(frozen=True)
class Outputs:
    obstacle: Annotated[tuple[Obstacle, ...], StreamOut(Obstacle)] = ()


@dataclass(frozen=True, slots=True)
class Latest:
    ultrasonic: Distance | None = None
    lidar: Distance | None = None


@register("perception.obstacle_fusion")
@final
@dataclass(frozen=True, slots=True)
class ObstacleFusion(AbstractNode[Latest, Inputs, Outputs]):
    max_age_s: float = 0.25  # 2.5 sensor periods at 10 Hz
    name: str = "obstacle_fusion"

    @override
    def init(self) -> Latest:
        return Latest()

    @override
    def step(self, state: Latest, inputs: Inputs, t: Time, /) -> tuple[Latest, Outputs]:
        latest = Latest(
            ultrasonic=inputs.ultrasonic[-1] if inputs.ultrasonic else state.ultrasonic,
            lidar=inputs.lidar[-1] if inputs.lidar else state.lidar,
        )
        readings = [(ULTRASONIC, latest.ultrasonic), (LIDAR, latest.lidar)]
        return latest, Outputs(obstacle=(fuse(readings, t, round(self.max_age_s * NS_PER_S)),))
