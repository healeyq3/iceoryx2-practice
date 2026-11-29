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
from dataclasses import dataclass
from typing import Annotated, final, override

from larry.core.clock import Time, seconds
from larry.nodes.guidance.geometry import Vec, distance, vec
from larry.messages import Guidance, Header, Mission, Obstacle, Path, VehicleState
from larry.core.node import AbstractNode
from larry.nodes.mission.state_machine import has_authority
from larry.core.ports import Latest, StateIn, StreamOut
from larry.core.registry import register
from larry.core.triggers import Activation, Every, Triggers


def along(start: Vec, goal: Vec, position: Vec, lookahead: float) -> Vec:
    """The unit direction toward the point `lookahead` ahead of the closest point on start -> goal."""
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    length2 = dx * dx + dy * dy
    s = 0.0 if length2 == 0.0 else max(0.0, min(1.0, ((position[0] - start[0]) * dx + (position[1] - start[1]) * dy) / length2))
    length = math.sqrt(length2)
    ahead = 1.0 if length == 0.0 else min(1.0, s + lookahead / length)
    tx, ty = start[0] + ahead * dx - position[0], start[1] + ahead * dy - position[1]
    n = math.hypot(tx, ty)
    return (0.0, 0.0) if n == 0.0 else (tx / n, ty / n)


def speed_to(d: float, cruise: float, decel: float, gain: float) -> float:
    """Cruise, slowing to stop at distance d."""
    return min(cruise, math.sqrt(2.0 * decel * d), gain * d)


def limit_forward(v: Vec, obstacle_m: float, margin: float, decel: float) -> Vec:
    """Limit the +x speed to what stops `margin` short of an obstacle `obstacle_m` ahead (NaN: no forward motion)."""
    if math.isnan(obstacle_m):
        return (min(v[0], 0.0), v[1])
    vmax = math.sqrt(2.0 * decel * max(0.0, obstacle_m - margin))  # inf for inf
    return (min(v[0], vmax), v[1])


@final
@dataclass(frozen=True, slots=True)
class Inputs:
    mission: Annotated[Latest[Mission], StateIn(Mission)]
    path: Annotated[Latest[Path], StateIn(Path)]
    vehicle_state: Annotated[Latest[VehicleState], StateIn(VehicleState)]
    obstacle: Annotated[Latest[Obstacle], StateIn(Obstacle)]


@final
@dataclass(frozen=True, slots=True)
class Outputs:
    guidance: Annotated[tuple[Guidance, ...], StreamOut(Guidance)] = ()


@register("guidance.trajectory")
@final
@dataclass(frozen=True, slots=True)
class Trajectory(AbstractNode[None, Inputs, Outputs]):
    rate_hz: float = 10.0
    cruise_mps: float = 2.0
    decel_mps2: float = 0.5
    approach_gain_per_s: float = 0.5
    lookahead_m: float = 2.0
    obstacle_margin_m: float = 2.0
    obstacle_decel_mps2: float = 0.5
    max_age_s: float = 0.5  # older vehicle state or obstacle picture is stale
    name: str = "trajectory"

    @override
    def init(self) -> None:
        return None

    @override
    def triggers(self) -> Triggers:
        return (Every(seconds(1.0 / self.rate_hz)),)

    @override
    def step(self, state: None, inputs: Inputs, act: Activation, /) -> tuple[None, Outputs]:
        v = self.setpoint(inputs, act.t)
        return state, Outputs(() if v is None else (Guidance(Header(act.t), v),))

    def setpoint(self, inputs: Inputs, t: Time) -> Vec | None:
        """None: no authority, write nothing. Else the velocity setpoint."""
        mission, path, vehicle, obstacle = inputs.mission.value, inputs.path.value, inputs.vehicle_state.value, inputs.obstacle.value
        if mission is None or not has_authority(mission.phase):
            return None
        if vehicle is None or not self.fresh(vehicle.header.stamp_ns, t) or path is None or not path.valid:
            return (0.0, 0.0)  # hold
        position, goal = vec(vehicle.position), vec(path.goal)
        direction = along(vec(path.start), goal, position, self.lookahead_m)
        speed = speed_to(distance(position, goal), self.cruise_mps, self.decel_mps2, self.approach_gain_per_s)
        ahead = obstacle.distance_m if obstacle is not None and self.fresh(obstacle.header.stamp_ns, t) else math.nan
        return limit_forward((direction[0] * speed, direction[1] * speed), ahead, self.obstacle_margin_m, self.obstacle_decel_mps2)

    def fresh(self, stamp: Time, t: Time) -> bool:
        return t - stamp <= seconds(self.max_age_s)
