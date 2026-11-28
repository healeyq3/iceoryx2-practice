"""Cruise: a stand-in guidance source until mission logic exists (step 5).

Publishes a constant velocity setpoint every tick on port `guidance`. The
planner and trajectory nodes of step 5 replace it. It knows nothing about
obstacles: stopping is the emergency brake's job, and the control unit gives
the brake priority over guidance.
"""

from dataclasses import dataclass
from typing import Annotated, final, override

from larry.clock import Time
from larry.messages import Guidance, Header
from larry.node import AbstractNode
from larry.ports import StreamOut
from larry.registry import register


@dataclass(frozen=True)
class Inputs:
    pass


@dataclass(frozen=True)
class Outputs:
    guidance: Annotated[tuple[Guidance, ...], StreamOut(Guidance)] = ()


@register("guidance.cruise")
@final
@dataclass(frozen=True, slots=True)
class Cruise(AbstractNode[None, Inputs, Outputs]):
    velocity_x_mps: float = 2.0
    velocity_y_mps: float = 0.0
    name: str = "cruise"

    @override
    def init(self) -> None:
        return None

    @override
    def step(self, state: None, _inputs: Inputs, t: Time, /) -> tuple[None, Outputs]:
        setpoint = Guidance(header=Header(stamp_ns=t))
        setpoint.velocity[:] = (self.velocity_x_mps, self.velocity_y_mps)
        return state, Outputs(guidance=(setpoint,))
