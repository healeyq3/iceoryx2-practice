"""Planner (R-F-03): a straight-line path from where Larry is to the mission goal.

Triggers: the mission state changes. The path is a State: it is written when
the goal changes (and invalid when there is no goal), and the trajectory
node reads it on its own period. Real planning is a non-goal (about-larry.md §8).
"""

from dataclasses import dataclass, field
from typing import Annotated, final, override

from larry.nodes.guidance.geometry import Vec, vec
from larry.messages import Header, Mission, Path, VehicleState
from larry.core.node import AbstractNode, NoParams
from larry.core.ports import Latest, StateIn, StateOut
from larry.core.registry import register
from larry.core.triggers import Activation, OnWrite, Triggers


@final
@dataclass(frozen=True, slots=True)
class Inputs:
    mission: Annotated[Latest[Mission], StateIn(Mission)]
    """The goal (`has_goal`, `goal`). A write triggers the step."""
    vehicle_state: Annotated[Latest[VehicleState], StateIn(VehicleState)]
    """The start of the path. Read only; a write does not trigger the step."""


@final
@dataclass(frozen=True, slots=True)
class Outputs:
    path: Annotated[Path | None, StateOut(Path)] = None
    """From the vehicle position to the goal (local frame). `valid=False`: no goal. None: unchanged."""


@register("guidance.straight_line_planner")
@final
@dataclass(slots=True)
class StraightLinePlanner(AbstractNode[NoParams, Inputs, Outputs]):
    """Plans a straight line when the goal changes (R-F-03); see the module docstring.

    Triggers: OnWrite mission only; the path start is the vehicle position at that step.
    """

    name: str = "planner"
    params: NoParams = field(default_factory=NoParams)
    goal: Vec | None = field(default=None, init=False)
    """State: the goal of the current path (None: no path)."""

    @override
    def triggers(self) -> Triggers:
        return (OnWrite("mission"),)

    @override
    def step(self, inputs: Inputs, act: Activation, /) -> Outputs:
        mission, vehicle = inputs.mission.value, inputs.vehicle_state.value
        # No vehicle position means no start point: treat it as no goal.
        goal = vec(mission.goal) if mission is not None and mission.has_goal and vehicle is not None else None
        if goal == self.goal:
            return Outputs()
        self.goal = goal
        if goal is None or vehicle is None:
            return Outputs(Path(Header(act.t_ns), False, (0.0, 0.0), (0.0, 0.0)))
        return Outputs(Path(Header(act.t_ns), True, vec(vehicle.position), goal))
