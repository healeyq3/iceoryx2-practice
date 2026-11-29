"""Planner (R-F-03): a straight-line path from where Larry is to the mission goal.

Triggers: the mission state changes. The path is a State: it is written when
the goal changes (and invalid when there is no goal), and the trajectory
node reads it on its own period. Real planning is a non-goal (about-larry.md §8).
"""

from dataclasses import dataclass
from typing import Annotated, final, override

from larry.nodes.guidance.geometry import Vec, vec
from larry.messages import Header, Mission, Path, VehicleState
from larry.core.node import AbstractNode
from larry.core.ports import Latest, StateIn, StateOut
from larry.core.registry import register
from larry.core.triggers import Activation, OnWrite, Triggers


@final
@dataclass(frozen=True, slots=True)
class Inputs:
    mission: Annotated[Latest[Mission], StateIn(Mission)]
    vehicle_state: Annotated[Latest[VehicleState], StateIn(VehicleState)]


@final
@dataclass(frozen=True, slots=True)
class Outputs:
    path: Annotated[Path | None, StateOut(Path)] = None


@register("guidance.straight_line_planner")
@final
@dataclass(frozen=True, slots=True)
class StraightLinePlanner(AbstractNode[Vec | None, Inputs, Outputs]):
    """State: the goal of the current path (None: no path)."""

    name: str = "planner"

    @override
    def init(self) -> Vec | None:
        return None

    @override
    def triggers(self) -> Triggers:
        return (OnWrite("mission"),)

    @override
    def step(self, state: Vec | None, inputs: Inputs, act: Activation, /) -> tuple[Vec | None, Outputs]:
        m, v = inputs.mission.value, inputs.vehicle_state.value
        goal = vec(m.goal) if m is not None and m.has_goal and v is not None else None
        if goal == state:
            return state, Outputs()
        if goal is None or v is None:
            return None, Outputs(Path(Header(act.t), False, (0.0, 0.0), (0.0, 0.0)))
        return goal, Outputs(Path(Header(act.t), True, vec(v.position), goal))
