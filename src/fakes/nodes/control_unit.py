"""Fake control unit (docs/about-larry.md §1, §7): the minimum that closes the loop.

- Executes the maneuver the MU requests (port `maneuver`, latest value; the
  authority handover, docs/mission.md), and reports it (port `status`, every
  tick; this acknowledges the request):
  - HOLD, PARK: velocity setpoint zero. PARK is `done` once stopped.
  - FOLLOW_GUIDANCE: the MU has authority; follow its velocity setpoints (port
    `guidance`). Guidance in any other maneuver is ignored.
  - LEAVE_BASE: the CU's own maneuver: drive `leave_distance_m` forward (+x) at
    `leave_speed_mps`, stop, and report `done`.
  On a maneuver change the setpoint resets to zero (no stale guidance).
- A proportional velocity controller: a = gain * (v_setpoint - v), limited to
  `max_accel_mps2`.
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
from typing import Annotated, Any, final, override

from larry.clock import Time
from larry.messages import Actuation, BrakeCommand, ControlUnitStatus, Guidance, Header, Maneuver, ManeuverRequest, State
from larry.node import AbstractNode
from larry.ports import StreamIn, StreamOut
from larry.registry import register

from fakes.noise import rng

ESTIMATE_NOISE = 2  # noise stream id (fakes.noise)
STOPPED_MPS = 0.05

type Vec = tuple[float, float]


@dataclass(frozen=True)
class Inputs:
    guidance: Annotated[tuple[Guidance, ...], StreamIn(Guidance)]
    brake: Annotated[tuple[BrakeCommand, ...], StreamIn(BrakeCommand)]
    maneuver: Annotated[tuple[ManeuverRequest, ...], StreamIn(ManeuverRequest)]
    truth: Annotated[tuple[State, ...], StreamIn(State)]


@dataclass(frozen=True)
class Outputs:
    actuation: Annotated[tuple[Actuation, ...], StreamOut(Actuation)] = ()
    state: Annotated[tuple[State, ...], StreamOut(State)] = ()
    status: Annotated[tuple[ControlUnitStatus, ...], StreamOut(ControlUnitStatus)] = ()


@dataclass(frozen=True)
class Memory:
    setpoint: Vec = (0.0, 0.0)  # last guidance received in FOLLOW_GUIDANCE
    velocity: Vec = (0.0, 0.0)  # last true velocity received
    position: Vec = (0.0, 0.0)  # last true position received
    braking: bool = False
    maneuver: Maneuver = Maneuver.HOLD
    origin: Vec = (0.0, 0.0)  # position when the maneuver started


def clamp_norm(v: Vec, limit: float) -> Vec:
    n = math.hypot(*v)
    return v if n <= limit else (v[0] * limit / n, v[1] * limit / n)


def vec(xs: Any) -> Vec:
    """A message's float[2] (a ctypes array) as a tuple."""
    return (float(xs[0]), float(xs[1]))


@register("fake.control_unit")
@final
@dataclass(frozen=True, slots=True)
class FakeControlUnit(AbstractNode[Memory, Inputs, Outputs]):
    gain_per_s: float = 2.0
    max_accel_mps2: float = 1.0
    brake_decel_mps2: float = 6.0
    leave_distance_m: float = 3.0
    leave_speed_mps: float = 1.0
    position_noise_m: float = 0.05
    velocity_noise_mps: float = 0.02
    seed: int = 0
    name: str = "control_unit"

    @override
    def init(self) -> Memory:
        return Memory()

    @override
    def step(self, state: Memory, inputs: Inputs, t: Time, /) -> tuple[Memory, Outputs]:
        truth = inputs.truth[-1] if inputs.truth else None
        position = vec(truth.position) if truth is not None else state.position
        maneuver = Maneuver(inputs.maneuver[-1].maneuver) if inputs.maneuver else state.maneuver
        changed = maneuver is not state.maneuver
        setpoint = (0.0, 0.0) if changed else state.setpoint
        if maneuver is Maneuver.FOLLOW_GUIDANCE and inputs.guidance:
            setpoint = vec(inputs.guidance[-1].velocity)
        mem = Memory(
            setpoint=setpoint,
            velocity=vec(truth.velocity) if truth is not None else state.velocity,
            position=position,
            braking=state.braking or any(b.engaged for b in inputs.brake),
            maneuver=maneuver,
            origin=position if changed else state.origin,
        )
        accel = self.control(mem)
        estimates = tuple(self.estimate(s) for s in inputs.truth[-1:])
        status = ControlUnitStatus(header=Header(stamp_ns=t), maneuver=maneuver, done=self.done(mem))
        out = Outputs(actuation=(Actuation(header=Header(stamp_ns=t), acceleration=accel),), state=estimates, status=(status,))
        return mem, out

    def travelled(self, mem: Memory) -> float:
        return math.hypot(mem.position[0] - mem.origin[0], mem.position[1] - mem.origin[1])

    def target(self, mem: Memory) -> Vec:
        if mem.braking:
            return (0.0, 0.0)
        match mem.maneuver:
            case Maneuver.FOLLOW_GUIDANCE:
                return mem.setpoint
            case Maneuver.LEAVE_BASE if self.travelled(mem) < self.leave_distance_m:
                return (self.leave_speed_mps, 0.0)
            case _:
                return (0.0, 0.0)

    def done(self, mem: Memory) -> bool:
        stopped = math.hypot(*mem.velocity) < STOPPED_MPS
        match mem.maneuver:
            case Maneuver.LEAVE_BASE:
                return stopped and self.travelled(mem) >= self.leave_distance_m
            case Maneuver.PARK:
                return stopped
            case _:
                return False

    def control(self, mem: Memory) -> Vec:
        target = self.target(mem)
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
