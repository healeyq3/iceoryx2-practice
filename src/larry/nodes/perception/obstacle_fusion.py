"""Obstacle fusion: one obstacle picture from the ultrasonic sensor and the lidar.

The picture is the nearest reading over the *fresh* sources (sample age at
most `max_age_s`): a conservative minimum. inf: nothing in range. NaN: no
fresh source (unknown, not clear). The header stamp is the oldest sample used
(an estimate carries the time of its data).

Triggers: each new sample of either sensor, and a Deadline on each, so the
picture goes to NaN when the sensors go silent, not only at the next sample.
The latest sample of each source is this node's own state: fusing two
asynchronous streams needs it.
"""

import math
from dataclasses import dataclass, field
from typing import Annotated, Final, final, override

from larry.core.clock import Duration, Time, seconds
from larry.messages import Distance, Header, Obstacle
from larry.core.node import AbstractNode
from larry.core.ports import StateOut, StreamIn
from larry.core.registry import register
from larry.core.triggers import Activation, Deadline, OnWrite, Triggers

ULTRASONIC: Final = 1
"""Bit in `Obstacle.sources`."""
LIDAR: Final = 2
"""Bit in `Obstacle.sources`."""


def fuse(readings: list[tuple[int, Distance | None]], t: Time, max_age: Duration) -> Obstacle:
    """The obstacle picture at t from the latest reading of each source.

    Args:
        readings: (source bit, latest sample or None) per source.
        t: the time of the picture.
        max_age: a sample older than this at t is not used.

    Returns:
        The nearest fresh distance (inf passes through), stamped with the
        oldest sample used, and the bits of the sources used. With no fresh
        sample: NaN, stamped t, sources 0.
    """
    fresh = [(bit, d) for bit, d in readings if d is not None and t - d.header.stamp_ns <= max_age]
    if not fresh:
        return Obstacle(Header(t), math.nan, 0)
    return Obstacle(
        Header(min(d.header.stamp_ns for _, d in fresh)),
        min(d.distance_m for _, d in fresh),
        sum(bit for bit, _ in fresh),
    )


@final
@dataclass(frozen=True, slots=True)
class Inputs:
    ultrasonic: Annotated[tuple[Distance, ...], StreamIn(Distance)]
    """Ultrasonic samples (m, forward) since the last step."""
    lidar: Annotated[tuple[Distance, ...], StreamIn(Distance)]
    """Lidar samples (m, forward; inf: nothing in range) since the last step."""


@final
@dataclass(frozen=True, slots=True)
class Outputs:
    obstacle: Annotated[Obstacle | None, StateOut(Obstacle)] = None


@final
@dataclass(frozen=True, slots=True)
class Params:
    """The params of `ObstacleFusion` (config sets them; frozen: `step` reads them only)."""

    max_age_s: float = 0.25  # 2.5 periods at 10 Hz


@register("perception.obstacle_fusion")
@final
@dataclass(slots=True)
class ObstacleFusion(AbstractNode[Params, Inputs, Outputs]):
    """Writes the fused obstacle picture on each sample and each sensor deadline; see the module docstring."""

    name: str = "obstacle_fusion"
    params: Params = field(default_factory=Params)
    ultrasonic: Distance | None = field(default=None, init=False)
    """State: the latest ultrasonic sample (None: none yet)."""
    lidar: Distance | None = field(default=None, init=False)
    """State: the latest lidar sample (None: none yet)."""

    @override
    def triggers(self) -> Triggers:
        age = seconds(self.params.max_age_s)
        return (OnWrite("ultrasonic"), OnWrite("lidar"), Deadline("ultrasonic", age), Deadline("lidar", age))

    @override
    def step(self, inputs: Inputs, act: Activation, /) -> Outputs:
        if inputs.ultrasonic:
            self.ultrasonic = inputs.ultrasonic[-1]
        if inputs.lidar:
            self.lidar = inputs.lidar[-1]
        # No picture at t0, even if a sample arrives at t0: the next sample or deadline writes the first one.
        if act.started:
            return Outputs()
        return Outputs(fuse([(ULTRASONIC, self.ultrasonic), (LIDAR, self.lidar)], act.t, seconds(self.params.max_age_s)))
