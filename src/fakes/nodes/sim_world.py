"""Sim world: Larry's motion and a wall, in 2D (docs/about-larry.md §7).

Integrates Larry as a point mass driven by the control unit's applied
acceleration (port `actuation`, zero-order hold between messages). The world has
one obstacle: a wall, the line x = `wall_x_m`. Larry starts at (`start_x_m`, 0).

Publishes what the sensor pipeline would, not raw sensor data:
- `distance`: distance to the wall plus seeded noise (the ultrasonic reader's
  output), and `alarms`: OBSTACLE_TOO_CLOSE below `threshold_m`. So in sim this
  node replaces the ultrasonic sensor node (configs/sim.toml).
- `lidar`: the lidar pipeline's nearest obstacle ahead: the wall distance with
  its own seeded noise, or `inf` beyond `lidar_range_m`.
- `battery`: the state of charge. It drains with time (`battery_drain_per_s`)
  and with distance driven (`battery_drain_per_m`), from `battery_initial`.
- `truth`: Larry's true state, for the fake control unit's "estimator".
- `health`: WALL_WAS_HIT once, if Larry reaches the wall (it then stops dead).

Every output is stamped with the tick time `t` (E-12): the world is the source
of sample times in sim.
"""

import math
from dataclasses import dataclass, replace
from typing import Annotated, final, override

from larry.clock import NS_PER_S, Time
from larry.messages import Actuation, Battery, Distance, DistanceEvent, Header, HealthEvent, State
from larry.node import AbstractNode
from larry.ports import EventOut, StreamIn, StreamOut
from larry.registry import register

from fakes.noise import rng

DISTANCE_NOISE = 1  # noise stream ids (fakes.noise)
LIDAR_NOISE = 3


@dataclass(frozen=True)
class Inputs:
    actuation: Annotated[tuple[Actuation, ...], StreamIn(Actuation)]


@dataclass(frozen=True)
class Outputs:
    distance: Annotated[tuple[Distance, ...], StreamOut(Distance)] = ()
    alarms: Annotated[tuple[DistanceEvent, ...], EventOut(DistanceEvent)] = ()
    truth: Annotated[tuple[State, ...], StreamOut(State)] = ()
    health: Annotated[tuple[HealthEvent, ...], EventOut(HealthEvent)] = ()
    lidar: Annotated[tuple[Distance, ...], StreamOut(Distance)] = ()
    battery: Annotated[tuple[Battery, ...], StreamOut(Battery)] = ()


type Vec = tuple[float, float]


@dataclass(frozen=True)
class World:
    position: Vec
    velocity: Vec = (0.0, 0.0)
    acceleration: Vec = (0.0, 0.0)  # held until the next actuation message
    t: Time | None = None  # time of `position`; None before the first tick
    hit: bool = False
    charge: float = 1.0


@register("fake.sim.world")
@final
@dataclass(frozen=True, slots=True)
class SimWorld(AbstractNode[World, Inputs, Outputs]):
    start_x_m: float = 0.0
    wall_x_m: float = 20.0
    threshold_m: float = 5.0
    noise_m: float = 0.02
    lidar_range_m: float = 40.0
    lidar_noise_m: float = 0.05
    battery_initial: float = 1.0
    battery_drain_per_s: float = 0.0
    battery_drain_per_m: float = 0.0
    seed: int = 0
    name: str = "sim_world"

    def __check_init__(self) -> None:
        if self.start_x_m >= self.wall_x_m:
            raise ValueError(f"{self.name}: start_x_m ({self.start_x_m}) must be before the wall ({self.wall_x_m})")

    @override
    def init(self) -> World:
        return World(position=(self.start_x_m, 0.0), charge=self.battery_initial)

    @override
    def step(self, state: World, inputs: Inputs, t: Time, /) -> tuple[World, Outputs]:
        world = self.integrate(state, t)
        hit_now = world.hit and not state.hit

        wall = self.wall_x_m - world.position[0]
        measured = max(0.0, wall + rng(self.seed, DISTANCE_NOISE, t).gauss(0.0, self.noise_m))
        lidar = max(0.0, wall + rng(self.seed, LIDAR_NOISE, t).gauss(0.0, self.lidar_noise_m)) if wall <= self.lidar_range_m else math.inf
        header = Header(stamp_ns=t)
        out = Outputs(
            distance=(Distance(header=header, distance_in_meters=measured),),
            alarms=(DistanceEvent.OBSTACLE_TOO_CLOSE,) if measured < self.threshold_m else (),
            truth=(State(header=header, position=world.position, velocity=world.velocity),),
            health=(HealthEvent.WALL_WAS_HIT,) if hit_now else (),
            lidar=(Distance(header=header, distance_in_meters=lidar),),
            battery=(Battery(header=header, charge=world.charge),),
        )
        if inputs.actuation:  # applies from t on
            world = replace(world, acceleration=tuple(inputs.actuation[-1].acceleration))  # pyright: ignore[reportArgumentType]
        return world, out

    def integrate(self, world: World, t: Time) -> World:
        """Advance from world.t to t (semi-implicit Euler, one step)."""
        dt = 0.0 if world.t is None else (t - world.t) / NS_PER_S
        if world.hit:
            return replace(world, t=t)
        (x, y), (vx, vy), (ax, ay) = world.position, world.velocity, world.acceleration
        vx, vy = vx + ax * dt, vy + ay * dt
        x, y = x + vx * dt, y + vy * dt
        moved = math.hypot(x - world.position[0], y - world.position[1])
        charge = max(0.0, world.charge - self.battery_drain_per_s * dt - self.battery_drain_per_m * moved)
        if x >= self.wall_x_m:  # crash: stop dead at the wall
            return World(position=(self.wall_x_m, y), t=t, hit=True, charge=charge)
        return World(position=(x, y), velocity=(vx, vy), acceleration=(ax, ay), t=t, charge=charge)
