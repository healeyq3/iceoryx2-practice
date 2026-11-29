"""Sim world: Larry's motion and a wall, in 2D (docs/about-larry.md §7).

Integrates Larry as a point mass driven by the control unit's applied
acceleration (input `actuation`, held between messages). One obstacle: the
wall x = `wall_x_m`. Larry starts at (`start_x_m`, 0).

It writes what the sensor pipelines would, not raw sensor data, each on the
sensor's own period (R-N-01):

| Output     | Kind   | Trigger                 | What                                        |
|------------|--------|-------------------------|---------------------------------------------|
| ultrasonic | Stream | Every 0.1 s             | distance to the wall + seeded noise         |
| lidar      | Stream | Every 0.1 s, +0.05 s    | same, own noise; inf beyond `lidar_range_m` |
| battery    | State  | Every 1 s               | charge: drains with time and distance       |
| truth      | State  | Every physics step      | Larry's true state, for the fake control unit |

Each output is stamped with its sample time t: the world is the source of
sample times in sim.
"""

import math
from dataclasses import dataclass, replace
from typing import Annotated, Final, final, override

from larry.core.clock import NS_PER_S, Time, seconds
from larry.nodes.guidance.geometry import Vec, vec
from larry.messages import Actuation, Battery, Distance, Header, VehicleState
from larry.core.node import AbstractNode
from larry.core.ports import StateOut, StreamIn, StreamOut
from larry.core.registry import register
from larry.core.triggers import Activation, Every, Triggers

from fakes.noise import rng

ULTRASONIC_NOISE: Final = 1  # noise stream ids (fakes.noise)
LIDAR_NOISE: Final = 3


@final
@dataclass(frozen=True, slots=True)
class Inputs:
    actuation: Annotated[tuple[Actuation, ...], StreamIn(Actuation)]


@final
@dataclass(frozen=True, slots=True)
class Outputs:
    ultrasonic: Annotated[tuple[Distance, ...], StreamOut(Distance)] = ()
    lidar: Annotated[tuple[Distance, ...], StreamOut(Distance)] = ()
    battery: Annotated[Battery | None, StateOut(Battery)] = None
    truth: Annotated[VehicleState | None, StateOut(VehicleState)] = None


@final
@dataclass(frozen=True, slots=True)
class World:
    position: Vec
    velocity: Vec = (0.0, 0.0)
    acceleration: Vec = (0.0, 0.0)  # held until the next actuation message
    t: Time | None = None  # time of `position`; None before the first step
    hit: bool = False
    charge: float = 1.0


@register("fake.sim_world")
@final
@dataclass(frozen=True, slots=True)
class SimWorld(AbstractNode[World, Inputs, Outputs]):
    physics_s: float = 0.02
    sensor_s: float = 0.1
    battery_s: float = 1.0
    start_x_m: float = 0.0
    wall_x_m: float = 30.0
    noise_m: float = 0.02
    lidar_range_m: float = 40.0
    lidar_noise_m: float = 0.05
    battery_initial: float = 1.0
    battery_drain_per_s: float = 0.0
    battery_drain_per_m: float = 0.0
    seed: int = 0
    name: str = "sim_world"

    def __check_init__(self) -> None:  # pyright: ignore[reportImplicitOverride]  # adds a check; the base's still runs (larry.core.abstract)
        if self.start_x_m >= self.wall_x_m:
            raise ValueError(f"{self.name}: start_x_m ({self.start_x_m}) must be before the wall ({self.wall_x_m})")

    @override
    def init(self) -> World:
        return World(position=(self.start_x_m, 0.0), charge=self.battery_initial)

    @override
    def triggers(self) -> Triggers:
        sensor = seconds(self.sensor_s)
        return (
            Every(seconds(self.physics_s), "physics"),
            Every(sensor, "ultrasonic"),
            Every(sensor, "lidar", offset=sensor // 2),
            Every(seconds(self.battery_s), "battery"),
        )

    @override
    def step(self, state: World, inputs: Inputs, act: Activation, /) -> tuple[World, Outputs]:
        t = act.t
        world = self.integrate(state, t)
        wall = self.wall_x_m - world.position[0]
        header = Header(t)
        ultrasonic = max(0.0, wall + rng(self.seed, ULTRASONIC_NOISE, t).gauss(0.0, self.noise_m))
        lidar = max(0.0, wall + rng(self.seed, LIDAR_NOISE, t).gauss(0.0, self.lidar_noise_m)) if wall <= self.lidar_range_m else math.inf
        out = Outputs(
            ultrasonic=(Distance(header, ultrasonic),) if act.ticked("ultrasonic") else (),
            lidar=(Distance(header, lidar),) if act.ticked("lidar") else (),
            battery=Battery(header, world.charge) if act.ticked("battery") else None,
            truth=VehicleState(header, world.position, world.velocity),
        )
        if inputs.actuation:  # applies from t on
            world = replace(world, acceleration=vec(inputs.actuation[-1].acceleration))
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
