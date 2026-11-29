"""Straight-line planner and trajectory: velocity setpoints to the mission goal (R-F-03).

- Plan: a straight line from the current position to `Mission.goal`.
- Trajectory: the speed along that line is `cruise_mps`, reduced so that Larry
  can stop at the goal with `decel_mps2` (v = sqrt(2 a d)), and near the goal
  to `approach_gain_per_s` * d. The linear part keeps the final approach stable
  with the delay of the guidance loop (4 ticks over MAVLink): sqrt(2 a d) has
  an unbounded gain at d = 0 and oscillates about the goal. The control unit
  limits the acceleration, so the profile needs no ramp-up.
- Obstacles: the fused obstacle is ahead (+x; the sensors look forward). The
  forward speed is limited so that Larry could stop `obstacle_margin_m` short
  of it with `obstacle_decel_mps2`. With no fresh obstacle picture, Larry does
  not drive forward. The planner only slows down: stopping for an obstacle
  that is too close is the emergency brake's job (R-F-04).

Publishes guidance only while the MU has guidance authority (larry.nodes.mission).
If the vehicle state is stale (control-unit link lost), it commands zero
velocity: hold position (about-larry.md §5). It replaces `guidance.cruise`; both
have the same `guidance` port.
"""

import math
from dataclasses import dataclass
from typing import Annotated, final, override

from larry.clock import NS_PER_S, Time
from larry.messages import Guidance, Header, Mission, Obstacle, Phase, State
from larry.node import AbstractNode
from larry.nodes.mission import has_authority
from larry.ports import StreamIn, StreamOut
from larry.registry import register

type Vec = tuple[float, float]


def toward(goal: Vec, position: Vec, cruise: float, decel: float, gain: float) -> Vec:
    """The velocity along the straight line to `goal`, slowing to stop there."""
    dx, dy = goal[0] - position[0], goal[1] - position[1]
    d = math.hypot(dx, dy)
    if d == 0.0:
        return (0.0, 0.0)
    speed = min(cruise, math.sqrt(2.0 * decel * d), gain * d)
    return (dx / d * speed, dy / d * speed)


def limit_forward(v: Vec, obstacle_m: float, margin: float, decel: float) -> Vec:
    """Limit the +x speed to what stops `margin` short of an obstacle `obstacle_m` ahead.
    NaN (no fresh obstacle picture): no forward motion."""
    if math.isnan(obstacle_m):
        return (min(v[0], 0.0), v[1])
    vmax = math.sqrt(2.0 * decel * max(0.0, obstacle_m - margin))  # inf for inf
    return (min(v[0], vmax), v[1])


@dataclass(frozen=True)
class Inputs:
    mission: Annotated[tuple[Mission, ...], StreamIn(Mission)]
    vehicle_state: Annotated[tuple[State, ...], StreamIn(State)]
    obstacle: Annotated[tuple[Obstacle, ...], StreamIn(Obstacle)]


@dataclass(frozen=True)
class Outputs:
    guidance: Annotated[tuple[Guidance, ...], StreamOut(Guidance)] = ()


@dataclass(frozen=True, slots=True)
class Latest:
    """The latest message of each input (received copies; never mutated)."""

    mission: Mission | None = None
    vehicle: State | None = None
    obstacle: Obstacle | None = None


@register("guidance.straight_line")
@final
@dataclass(frozen=True, slots=True)
class StraightLinePlanner(AbstractNode[Latest, Inputs, Outputs]):
    cruise_mps: float = 2.0
    decel_mps2: float = 0.5
    approach_gain_per_s: float = 0.5
    obstacle_margin_m: float = 2.0
    obstacle_decel_mps2: float = 0.5
    max_age_s: float = 0.5  # older vehicle state or obstacle picture is stale
    name: str = "planner"

    @override
    def init(self) -> Latest:
        return Latest()

    @override
    def step(self, state: Latest, inputs: Inputs, t: Time, /) -> tuple[Latest, Outputs]:
        latest = Latest(
            mission=inputs.mission[-1] if inputs.mission else state.mission,
            vehicle=inputs.vehicle_state[-1] if inputs.vehicle_state else state.vehicle,
            obstacle=inputs.obstacle[-1] if inputs.obstacle else state.obstacle,
        )
        v = self.setpoint(latest, t)
        if v is None:
            return latest, Outputs()
        return latest, Outputs(guidance=(Guidance(header=Header(stamp_ns=t), velocity=v),))

    def setpoint(self, latest: Latest, t: Time) -> Vec | None:
        """None: no authority, publish nothing. Else the velocity setpoint."""
        mission, vehicle, obstacle = latest.mission, latest.vehicle, latest.obstacle
        if mission is None or not has_authority(Phase(mission.phase)):
            return None
        if vehicle is None or not self.fresh(vehicle.header.stamp_ns, t) or not mission.has_goal:
            return (0.0, 0.0)  # hold
        position = (vehicle.position[0], vehicle.position[1])
        v = toward((mission.goal[0], mission.goal[1]), position, self.cruise_mps, self.decel_mps2, self.approach_gain_per_s)
        fresh = obstacle is not None and self.fresh(obstacle.header.stamp_ns, t)
        ahead = obstacle.distance_in_meters if obstacle is not None and fresh else math.nan
        return limit_forward(v, ahead, self.obstacle_margin_m, self.obstacle_decel_mps2)

    def fresh(self, stamp: Time, t: Time) -> bool:
        return t - stamp <= self.max_age_s * NS_PER_S
