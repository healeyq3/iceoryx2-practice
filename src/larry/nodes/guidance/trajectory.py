"""Trajectory (R-F-03, R-N-01): velocity setpoints along the path, at `rate_hz`.

Triggers: its own period (guidance to the control unit is 10 Hz). Reads the
latest path, vehicle state, obstacle picture and mission (State inputs).

- Along the path: steer toward a point `lookahead_m` ahead of the closest
  point on the line (cross-track correction).
- Speed: min(cruise, sqrt(2 a d), k d), d = distance to the goal. sqrt(2 a d)
  decelerates at `decel_mps2`; the linear part (`approach_gain_per_s`) keeps
  the final approach stable with the guidance loop's delay.
- Obstacles: the sensors look forward (+x). The +x speed is limited so Larry
  can stop `obstacle_margin_m` short of the fused obstacle. With no fresh
  picture, Larry does not drive forward. This only slows down: stopping for
  an obstacle that is too close is the emergency brake's job (R-F-04).
- Guidance only while the mission unit has authority. A stale vehicle state
  (control-unit link lost) gives zero velocity: hold (about-larry.md §5).
"""

import math
from dataclasses import dataclass, field
from typing import Annotated, final, override

from larry.core.clock import ns_from_s
from larry.nodes.guidance.geometry import Vec, distance, vec
from larry.messages import Guidance, Header, Mission, Obstacle, Path, VehicleState
from larry.core.node import AbstractNode
from larry.nodes.mission.state_machine import has_authority
from larry.core.ports import Latest, StateIn, StreamOut
from larry.core.registry import register
from larry.core.triggers import Activation, Every, Triggers


def along(start: Vec, goal: Vec, position: Vec, lookahead: float) -> Vec:
    """The unit direction toward the point `lookahead` (m) ahead of the closest point on start -> goal.

    The carrot point stays on the segment: it is the goal near the end.
    A zero-length segment aims at the goal. At the carrot point itself: (0, 0).
    """
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    length2 = dx * dx + dy * dy
    # s: the closest point on the segment, as a fraction of its length (0 at start, 1 at goal).
    s = 0.0 if length2 == 0.0 else max(0.0, min(1.0, ((position[0] - start[0]) * dx + (position[1] - start[1]) * dy) / length2))
    length = math.sqrt(length2)
    ahead = 1.0 if length == 0.0 else min(1.0, s + lookahead / length)
    tx, ty = start[0] + ahead * dx - position[0], start[1] + ahead * dy - position[1]
    n = math.hypot(tx, ty)
    return (0.0, 0.0) if n == 0.0 else (tx / n, ty / n)


def speed_to(d: float, cruise: float, decel: float, gain: float) -> float:
    """Cruise, slowing to stop at distance d: min(cruise, sqrt(2 decel d), gain d) (m/s). d must be >= 0."""
    return min(cruise, math.sqrt(2.0 * decel * d), gain * d)


def limit_forward(v: Vec, obstacle_m: float, margin: float, decel: float) -> Vec:
    """Limit the +x speed to what stops `margin` short of an obstacle `obstacle_m` ahead.

    NaN (unknown): no forward motion. inf (nothing in range): no limit.
    Within `margin`: no forward motion. The y component and reverse motion stay.
    """
    if math.isnan(obstacle_m):
        return (min(v[0], 0.0), v[1])
    vmax = math.sqrt(2.0 * decel * max(0.0, obstacle_m - margin))  # inf for inf
    return (min(v[0], vmax), v[1])


@final
@dataclass(frozen=True, slots=True)
class Inputs:
    mission: Annotated[Latest[Mission], StateIn(Mission)]
    """The phase: guidance only while the mission unit has authority."""
    path: Annotated[Latest[Path], StateIn(Path)]
    vehicle_state: Annotated[Latest[VehicleState], StateIn(VehicleState)]
    """Position and velocity (local frame). Older than `max_age_s`: stale, hold."""
    obstacle: Annotated[Latest[Obstacle], StateIn(Obstacle)]
    """Nearest obstacle ahead (+x, m). Older than `max_age_s`: unknown, no forward motion."""


@final
@dataclass(frozen=True, slots=True)
class Outputs:
    guidance: Annotated[tuple[Guidance, ...], StreamOut(Guidance)] = ()
    """One velocity setpoint (m/s, local frame) per step with authority; empty without."""


@final
@dataclass(frozen=True, slots=True)
class Params:
    """The params of `Trajectory` (config sets them; frozen: `step` reads them only)."""

    rate_hz: float = 10.0
    cruise_mps: float = 2.0
    decel_mps2: float = 0.5
    approach_gain_per_s: float = 0.5
    lookahead_m: float = 2.0
    obstacle_margin_m: float = 2.0
    obstacle_decel_mps2: float = 0.5
    max_age_s: float = 0.5  # older vehicle state or obstacle picture is stale


@register("guidance.trajectory")
@final
@dataclass(frozen=True, slots=True)
class Trajectory(AbstractNode[Params, Inputs, Outputs]):
    """Velocity setpoints along the path (R-F-03, R-N-01); the module docstring has the rules.

    Stateless (so frozen). Triggers: Every 1/`rate_hz`: guidance is periodic, so it does
    not react to each vehicle state.
    """

    name: str = "trajectory"
    params: Params = field(default_factory=Params)

    @override
    def triggers(self) -> Triggers:
        return (Every(ns_from_s(1.0 / self.params.rate_hz)),)

    @override
    def step(self, inputs: Inputs, act: Activation, /) -> Outputs:
        v = self.setpoint(inputs, act.t_ns)
        return Outputs(() if v is None else (Guidance(Header(act.t_ns), v),))

    def setpoint(self, inputs: Inputs, t_ns: int) -> Vec | None:
        """The velocity setpoint at t_ns (m/s). None: no authority, write nothing. (0, 0): hold."""
        mission, path, vehicle, obstacle = inputs.mission.value, inputs.path.value, inputs.vehicle_state.value, inputs.obstacle.value
        if mission is None or not has_authority(mission.phase):
            return None
        if vehicle is None or not self.fresh(vehicle.header.stamp_ns, t_ns) or path is None or not path.valid:
            return (0.0, 0.0)  # hold
        position, goal = vec(vehicle.position), vec(path.goal)
        direction = along(vec(path.start), goal, position, self.params.lookahead_m)
        speed = speed_to(distance(position, goal), self.params.cruise_mps, self.params.decel_mps2, self.params.approach_gain_per_s)
        ahead = obstacle.distance_m if obstacle is not None and self.fresh(obstacle.header.stamp_ns, t_ns) else math.nan
        return limit_forward((direction[0] * speed, direction[1] * speed), ahead, self.params.obstacle_margin_m, self.params.obstacle_decel_mps2)

    def fresh(self, stamp_ns: int, t_ns: int) -> bool:
        """Is a message stamped `stamp_ns` at most `max_age_s` old at t_ns?"""
        return t_ns - stamp_ns <= ns_from_s(self.params.max_age_s)
