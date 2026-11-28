"""Fake control unit (docs/about-larry.md §1, §7): the minimum that closes the loop.

- Follows guidance (port `guidance`, a velocity setpoint) with a proportional
  velocity controller: a = gain * (v_setpoint - v), limited to `max_accel_mps2`.
- The brake has priority (port `brake`): once a BrakeCommand with `engaged`
  arrives, the setpoint is zero for good (latched) and the limit is
  `brake_decel_mps2`.
- Publishes the applied acceleration (port `actuation`) for the sim world.
- "Estimates" state (port `state`): the sim truth plus seeded noise, stamped
  with the truth's sample time. That noise models what the mission unit sees.
  The controller itself uses the truth (a real control unit has a good
  estimator of its own; this fake does not pretend to be one).
"""

import math
from dataclasses import dataclass
from typing import Annotated, final, override

from larry.clock import Time
from larry.messages import Actuation, BrakeCommand, Guidance, Header, State
from larry.node import AbstractNode
from larry.ports import StreamIn, StreamOut
from larry.registry import register

from fakes.noise import rng

ESTIMATE_NOISE = 2  # noise stream id (fakes.noise)

type Vec = tuple[float, float]


@dataclass(frozen=True)
class Inputs:
    guidance: Annotated[tuple[Guidance, ...], StreamIn(Guidance)]
    brake: Annotated[tuple[BrakeCommand, ...], StreamIn(BrakeCommand)]
    truth: Annotated[tuple[State, ...], StreamIn(State)]


@dataclass(frozen=True)
class Outputs:
    actuation: Annotated[tuple[Actuation, ...], StreamOut(Actuation)] = ()
    state: Annotated[tuple[State, ...], StreamOut(State)] = ()


@dataclass(frozen=True)
class Memory:
    setpoint: Vec = (0.0, 0.0)  # last guidance received
    velocity: Vec = (0.0, 0.0)  # last true velocity received
    braking: bool = False


def clamp_norm(v: Vec, limit: float) -> Vec:
    n = math.hypot(*v)
    return v if n <= limit else (v[0] * limit / n, v[1] * limit / n)


@register("fake.control_unit")
@final
@dataclass(frozen=True, slots=True)
class FakeControlUnit(AbstractNode[Memory, Inputs, Outputs]):
    gain_per_s: float = 2.0
    max_accel_mps2: float = 1.0
    brake_decel_mps2: float = 6.0
    position_noise_m: float = 0.05
    velocity_noise_mps: float = 0.02
    seed: int = 0
    name: str = "control_unit"

    @override
    def init(self) -> Memory:
        return Memory()

    @override
    def step(self, state: Memory, inputs: Inputs, t: Time, /) -> tuple[Memory, Outputs]:
        mem = Memory(
            setpoint=tuple(inputs.guidance[-1].velocity) if inputs.guidance else state.setpoint,  # pyright: ignore[reportArgumentType]
            velocity=tuple(inputs.truth[-1].velocity) if inputs.truth else state.velocity,  # pyright: ignore[reportArgumentType]
            braking=state.braking or any(b.engaged for b in inputs.brake),
        )
        accel = self.control(mem)
        estimates = tuple(self.estimate(s) for s in inputs.truth[-1:])
        return mem, Outputs(actuation=(Actuation(header=Header(stamp_ns=t), acceleration=accel),), state=estimates)

    def control(self, mem: Memory) -> Vec:
        target = (0.0, 0.0) if mem.braking else mem.setpoint
        error = (target[0] - mem.velocity[0], target[1] - mem.velocity[1])
        limit = self.brake_decel_mps2 if mem.braking else self.max_accel_mps2
        return clamp_norm((self.gain_per_s * error[0], self.gain_per_s * error[1]), limit)

    def estimate(self, truth: State) -> State:
        r = rng(self.seed, ESTIMATE_NOISE, truth.header.stamp_ns)
        p, v = self.position_noise_m, self.velocity_noise_mps
        return State(
            header=Header(stamp_ns=truth.header.stamp_ns),
            position=(truth.position[0] + r.gauss(0.0, p), truth.position[1] + r.gauss(0.0, p)),
            velocity=(truth.velocity[0] + r.gauss(0.0, v), truth.velocity[1] + r.gauss(0.0, v)),
        )
