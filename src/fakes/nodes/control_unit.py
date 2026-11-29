"""Fake control unit (docs/about-larry.md §1, §7): the minimum that closes the loop.

The control unit is another computer; this node is all of it: its MAVLink
side and a toy controller.

| Trigger            | Does                                                                  |
|--------------------|-----------------------------------------------------------------------|
| OnWrite uplink     | guidance setpoints; brake and maneuver commands (acked at once)        |
| Every control_s    | velocity controller -> actuation; LOCAL_POSITION_NED + LARRY_CU_STATUS |
| Every heartbeat_s  | HEARTBEAT                                                             |
| Deadline uplink    | no frame from the MU for `heartbeat_timeout_s`: controlled stop (latched) |

- Maneuvers (the authority handover, docs/mission.md): HOLD and PARK command
  zero velocity (PARK is `done` once stopped); FOLLOW_GUIDANCE follows the
  MU's setpoints; LEAVE_BASE drives `leave_distance_m` forward and reports
  `done`. A maneuver command is "set state": the newest command ID wins.
  On a maneuver change the setpoint resets to zero.
- The brake has priority and latches (deceleration limit `brake_decel_mps2`).
- The "estimate" sent to the MU is the sim truth plus seeded noise.
- Before the first MU heartbeat, and after a controlled stop: HOLD.
"""

from dataclasses import dataclass, field, replace
from typing import Annotated, Final, final, override

from larry.core.clock import Time, seconds
from larry.nodes.guidance.geometry import Vec, clamp_norm, distance, norm, vec
from larry.mavlink import dialect
from larry.mavlink.codec import CONTROL_UNIT, LINK_DEPTH, MavMessage, pack, unpack
from larry.mavlink.reliable import Inbox
from larry.mavlink.translate import (
    CommandLong,
    Heartbeat,
    PositionTarget,
    ack,
    brake_from_mavlink,
    command_id,
    cu_status_to_mavlink,
    guidance_from_mavlink,
    heartbeat,
    maneuver_from_mavlink,
    state_to_mavlink,
)
from larry.messages import Actuation, ControlUnitStatus, Header, Maneuver, MavlinkFrame, VehicleState
from larry.core.node import AbstractNode
from larry.core.ports import Latest, StateIn, StreamIn, StreamOut
from larry.core.registry import register
from larry.core.triggers import Activation, Deadline, Every, OnWrite, Triggers

from fakes.noise import rng

ESTIMATE_NOISE: Final = 2  # noise stream id (fakes.noise)
STOPPED_MPS: Final = 0.05
"""Slower than this counts as stopped (m/s), for `done`."""


@final
@dataclass(frozen=True, slots=True)
class Inputs:
    uplink: Annotated[tuple[MavlinkFrame, ...], StreamIn(MavlinkFrame, depth=LINK_DEPTH)]
    """Frames from the mission unit: guidance, commands, heartbeats."""
    truth: Annotated[Latest[VehicleState], StateIn(VehicleState)]
    """Larry's true state from the sim world; the "estimate" is this plus noise."""


@final
@dataclass(frozen=True, slots=True)
class Outputs:
    downlink: Annotated[tuple[MavlinkFrame, ...], StreamOut(MavlinkFrame)] = ()
    """Frames to the mission unit: state, status, acks, heartbeats."""
    actuation: Annotated[tuple[Actuation, ...], StreamOut(Actuation)] = ()
    """The commanded acceleration (m/s^2, local frame), on the control tick."""


@final
@dataclass(frozen=True, slots=True)
class CuState:
    """The fake control unit's state, carried from one step to the next."""

    seq: int = 0
    """The next MAVLink sequence number."""
    inbox: Inbox = field(default_factory=Inbox)
    """Command IDs already applied (each command applies once)."""
    heard_mu: bool = False
    """A HEARTBEAT from the MU has arrived. Before that: HOLD, and no controlled stop on silence."""
    stopped: bool = False  # controlled stop (MU heartbeat lost): latched
    braking: bool = False  # emergency brake: latched
    maneuver: Maneuver = Maneuver.HOLD  # the newest maneuver the MU requested
    maneuver_id: int = 0  # its command ID
    origin: Vec | None = None  # position when the maneuver started
    setpoint: Vec = (0.0, 0.0)  # the latest guidance, in FOLLOW_GUIDANCE


@register("fake.control_unit")
@final
@dataclass(frozen=True, slots=True)
class FakeControlUnit(AbstractNode[CuState, Inputs, Outputs]):
    """The control unit (computer 2, sim only); the module docstring has the triggers and rules."""

    control_s: float = 0.02  # 50 Hz: state to the MU at 50 Hz (R-N-01)
    heartbeat_s: float = 1.0
    heartbeat_timeout_s: float = 3.0
    gain_per_s: float = 2.0
    """Velocity controller gain: acceleration = gain * velocity error (1/s)."""
    max_accel_mps2: float = 1.0
    brake_decel_mps2: float = 6.0
    leave_distance_m: float = 3.0
    leave_speed_mps: float = 1.0
    position_noise_m: float = 0.05
    velocity_noise_mps: float = 0.02
    seed: int = 0
    name: str = "control_unit"

    @override
    def init(self) -> CuState:
        return CuState()

    @override
    def triggers(self) -> Triggers:
        return (
            OnWrite("uplink"),
            Every(seconds(self.control_s), "control"),
            Every(seconds(self.heartbeat_s), "heartbeat"),
            Deadline("uplink", seconds(self.heartbeat_timeout_s)),
        )

    @override
    def step(self, state: CuState, inputs: Inputs, act: Activation, /) -> tuple[CuState, Outputs]:
        t, truth = act.t, inputs.truth.value
        position = vec(truth.position) if truth is not None else None
        s, send = self.receive(state, inputs.uplink, t, position)
        if act.missed("uplink") and s.heard_mu:
            s = replace(s, stopped=True)
        # A maneuver that came before the first truth has no origin yet: start it here.
        if s.origin is None and position is not None:
            s = replace(s, origin=position)

        actuation: tuple[Actuation, ...] = ()
        if act.ticked("control") and truth is not None:
            actuation = (Actuation(Header(t), self.control(s, truth)),)
            send.append(state_to_mavlink(self.estimate(truth)))
            send.append(cu_status_to_mavlink(ControlUnitStatus(Header(t), self.maneuver(s), self.done(s, truth))))
        if act.ticked("heartbeat") or act.started:
            send.append(heartbeat(dialect.MAV_TYPE_GROUND_ROVER))
        seq, frames = pack(send, CONTROL_UNIT, s.seq, t)
        return replace(s, seq=seq), Outputs(frames, actuation)

    def receive(self, s: CuState, frames: tuple[MavlinkFrame, ...], t: Time, position: Vec | None) -> tuple[CuState, list[MavMessage]]:
        """Apply the uplink frames. Returns the new state and the acks to send.

        `position` is the true position at t: a new maneuver starts there.
        Every copy of a known command is acked; an unknown command gets UNSUPPORTED.
        """
        send: list[MavMessage] = []
        for m in unpack(frames):
            if isinstance(m, Heartbeat):
                s = replace(s, heard_mu=True)
            elif isinstance(m, PositionTarget):
                if (g := guidance_from_mavlink(m, t)) is not None and s.maneuver is Maneuver.FOLLOW_GUIDANCE:
                    s = replace(s, setpoint=vec(g.velocity))
            elif isinstance(m, CommandLong):
                brake, request = brake_from_mavlink(m, t), maneuver_from_mavlink(m, t)
                if brake is None and request is None:
                    send.append(ack(m, dialect.MAV_RESULT_UNSUPPORTED))
                    continue
                inbox, new = s.inbox.receive(command_id(m))
                s = replace(s, inbox=inbox)
                if new and brake is not None:
                    s = replace(s, braking=True)
                if new and request is not None and command_id(m) > s.maneuver_id:  # newest wins
                    s = replace(s, maneuver=Maneuver(request.maneuver), maneuver_id=command_id(m), origin=position, setpoint=(0.0, 0.0))
                send.append(ack(m, dialect.MAV_RESULT_ACCEPTED))
        return s, send

    def maneuver(self, s: CuState) -> Maneuver:
        """The maneuver executed: the MU's request, unless not connected yet or stopped."""
        return s.maneuver if s.heard_mu and not s.stopped else Maneuver.HOLD

    def target(self, s: CuState, truth: VehicleState) -> Vec:
        """The target velocity (m/s, local frame) for the executed maneuver. The brake gives (0, 0)."""
        if s.braking:
            return (0.0, 0.0)
        match self.maneuver(s):
            case Maneuver.FOLLOW_GUIDANCE:
                return s.setpoint
            case Maneuver.LEAVE_BASE if self.travelled(s, truth) < self.leave_distance_m:
                return (self.leave_speed_mps, 0.0)
            case _:
                return (0.0, 0.0)

    def travelled(self, s: CuState, truth: VehicleState) -> float:
        """Distance (m) from where the maneuver started. 0.0 if that is not known."""
        return 0.0 if s.origin is None else distance(vec(truth.position), s.origin)

    def done(self, s: CuState, truth: VehicleState) -> bool:
        """The `done` flag of ControlUnitStatus: LEAVE_BASE driven and stopped, or PARK stopped. Else False."""
        stopped = norm(vec(truth.velocity)) < STOPPED_MPS
        match self.maneuver(s):
            case Maneuver.LEAVE_BASE:
                return stopped and self.travelled(s, truth) >= self.leave_distance_m
            case Maneuver.PARK:
                return stopped
            case _:
                return False

    def control(self, s: CuState, truth: VehicleState) -> Vec:
        """The acceleration (m/s^2): proportional on velocity error, limited to max_accel (brake_decel when braking)."""
        target, velocity = self.target(s, truth), vec(truth.velocity)
        error = (target[0] - velocity[0], target[1] - velocity[1])
        limit = self.brake_decel_mps2 if s.braking else self.max_accel_mps2
        return clamp_norm((self.gain_per_s * error[0], self.gain_per_s * error[1]), limit)

    def estimate(self, truth: VehicleState) -> VehicleState:
        """The state sent to the MU: the truth plus seeded Gaussian noise, with the truth's stamp."""
        r = rng(self.seed, ESTIMATE_NOISE, truth.header.stamp_ns)
        p, v = self.position_noise_m, self.velocity_noise_mps
        return VehicleState(
            Header(truth.header.stamp_ns),
            (truth.position[0] + r.gauss(0.0, p), truth.position[1] + r.gauss(0.0, p)),
            (truth.velocity[0] + r.gauss(0.0, v), truth.velocity[1] + r.gauss(0.0, v)),
        )
