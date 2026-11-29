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
| truth      | State  | every step              | Larry's true state, for the fake control unit |

Each output is stamped with its sample time t_ns: the world is the source of
sample times in sim.
"""

import math
from dataclasses import dataclass, field, replace
from typing import Annotated, Final, final, override

from larry.core.clock import NS_PER_S, ns_from_s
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
    """Acceleration commands from the fake control unit (m/s^2, local frame). The latest is held."""


@final
@dataclass(frozen=True, slots=True)
class Outputs:
    ultrasonic: Annotated[tuple[Distance, ...], StreamOut(Distance)] = ()
    """Distance to the wall ahead (m), on the ultrasonic tick."""
    lidar: Annotated[tuple[Distance, ...], StreamOut(Distance)] = ()
    """Distance to the wall ahead (m; inf out of range), on the lidar tick."""
    battery: Annotated[Battery | None, StateOut(Battery)] = None
    """State of charge (0 to 1), on the battery tick."""
    truth: Annotated[VehicleState | None, StateOut(VehicleState)] = None
    """Larry's true state (local frame), written every step."""


@final
@dataclass(frozen=True, slots=True)
class World:
    """The simulated world: Larry's true motion and battery."""

    position: Vec
    """m, local frame."""
    velocity: Vec = (0.0, 0.0)
    """m/s, local frame."""
    acceleration: Vec = (0.0, 0.0)  # held until the next actuation message
    t_ns: int | None = None  # time of `position`; None before the first step
    hit: bool = False
    """Latched: Larry hit the wall and stays there."""
    charge: float = 1.0
    """State of charge, 0 (empty) to 1 (full)."""


@final
@dataclass(frozen=True, slots=True)
class Params:
    """The params of `SimWorld` (config sets them; frozen: `step` reads them only)."""

    physics_s: float = 0.02
    sensor_s: float = 0.1
    battery_s: float = 1.0
    start_x_m: float = 0.0
    wall_x_m: float = 30.0
    noise_m: float = 0.02
    """Ultrasonic noise, standard deviation (m)."""
    lidar_range_m: float = 40.0
    lidar_noise_m: float = 0.05
    """Lidar noise, standard deviation (m)."""
    battery_initial: float = 1.0
    """Charge at t0_ns (0 to 1)."""
    battery_drain_per_s: float = 0.0
    """Charge lost per second (fraction/s)."""
    battery_drain_per_m: float = 0.0
    """Charge lost per metre driven (fraction/m)."""
    seed: int = 0


@register("fake.sim_world")
@final
@dataclass(slots=True)
class SimWorld(AbstractNode[Params, Inputs, Outputs]):
    """The vehicle, the world and the sensor pipelines (sim only); see the module docstring.

    Triggers: four Every periods (physics, ultrasonic, lidar, battery).
    Each step integrates to t_ns, writes the outputs whose period ticked, then
    takes the newest actuation, which applies from t_ns on.
    """

    name: str = "sim_world"
    params: Params = field(default_factory=Params)
    world: World = field(init=False)
    """State: the world now. Its start depends on the params, so `__post_init__` sets it."""

    def __post_init__(self) -> None:
        self.world = World(position=(self.params.start_x_m, 0.0), charge=self.params.battery_initial)

    def __check_init__(self) -> None:  # pyright: ignore[reportImplicitOverride]  # adds a check; the base's still runs (larry.core.abstract)
        if self.params.start_x_m >= self.params.wall_x_m:
            raise ValueError(f"{self.name}: start_x_m ({self.params.start_x_m}) must be before the wall ({self.params.wall_x_m})")

    @override
    def triggers(self) -> Triggers:
        sensor = ns_from_s(self.params.sensor_s)
        return (
            Every(ns_from_s(self.params.physics_s), "physics"),
            Every(sensor, "ultrasonic"),
            Every(sensor, "lidar", offset_ns=sensor // 2),
            Every(ns_from_s(self.params.battery_s), "battery"),
        )

    @override
    def step(self, inputs: Inputs, act: Activation, /) -> Outputs:
        t_ns = act.t_ns
        world = self.integrate(self.world, t_ns)
        wall = self.params.wall_x_m - world.position[0]
        header = Header(t_ns)
        ultrasonic = max(0.0, wall + rng(self.params.seed, ULTRASONIC_NOISE, t_ns).gauss(0.0, self.params.noise_m))
        lidar = max(0.0, wall + rng(self.params.seed, LIDAR_NOISE, t_ns).gauss(0.0, self.params.lidar_noise_m)) if wall <= self.params.lidar_range_m else math.inf
        out = Outputs(
            ultrasonic=(Distance(header, ultrasonic),) if act.ticked("ultrasonic") else (),
            lidar=(Distance(header, lidar),) if act.ticked("lidar") else (),
            battery=Battery(header, world.charge) if act.ticked("battery") else None,
            truth=VehicleState(header, world.position, world.velocity),
        )
        if inputs.actuation:  # applies from t_ns on
            world = replace(world, acceleration=vec(inputs.actuation[-1].acceleration))
        self.world = world
        return out

    def integrate(self, world: World, t_ns: int) -> World:
        """Advance from world.t_ns to t_ns (semi-implicit Euler, one step)."""
        dt = 0.0 if world.t_ns is None else (t_ns - world.t_ns) / NS_PER_S
        if world.hit:
            return replace(world, t_ns=t_ns)
        (x, y), (vx, vy), (ax, ay) = world.position, world.velocity, world.acceleration
        vx, vy = vx + ax * dt, vy + ay * dt
        x, y = x + vx * dt, y + vy * dt
        moved = math.hypot(x - world.position[0], y - world.position[1])
        charge = max(0.0, world.charge - self.params.battery_drain_per_s * dt - self.params.battery_drain_per_m * moved)
        if x >= self.params.wall_x_m:  # crash: stop dead at the wall
            return World(position=(self.params.wall_x_m, y), t_ns=t_ns, hit=True, charge=charge)
        return World(position=(x, y), velocity=(vx, vy), acceleration=(ax, ay), t_ns=t_ns, charge=charge)
