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

from dataclasses import dataclass, field
from typing import Annotated, Final, final, override

from larry.core.clock import ns_from_s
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
class Params:
    """The params of `FakeControlUnit` (config sets them; frozen: `step` reads them only)."""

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


@register("fake.control_unit")
@final
@dataclass(slots=True)
class FakeControlUnit(AbstractNode[Params, Inputs, Outputs]):
    """The control unit (computer 2, sim only); the module docstring has the triggers and rules."""

    name: str = "control_unit"
    params: Params = field(default_factory=Params)

    # --- state ---
    seq: int = field(default=0, init=False)
    """The next MAVLink sequence number."""
    inbox: Inbox = field(default_factory=Inbox, init=False)
    """Command IDs already applied (each command applies once)."""
    heard_mu: bool = field(default=False, init=False)
    """A HEARTBEAT from the MU has arrived. Before that: HOLD, and no controlled stop on silence."""
    stopped: bool = field(default=False, init=False)
    """Controlled stop (MU heartbeat lost): latched."""
    braking: bool = field(default=False, init=False)
    """Emergency brake: latched."""
    requested: Maneuver = field(default=Maneuver.HOLD, init=False)
    """The newest maneuver the MU requested."""
    requested_id: int = field(default=0, init=False)
    """Its command ID."""
    origin: Vec | None = field(default=None, init=False)
    """Position when the maneuver started."""
    setpoint: Vec = field(default=(0.0, 0.0), init=False)
    """The latest guidance, in FOLLOW_GUIDANCE."""

    @override
    def triggers(self) -> Triggers:
        return (
            OnWrite("uplink"),
            Every(ns_from_s(self.params.control_s), "control"),
            Every(ns_from_s(self.params.heartbeat_s), "heartbeat"),
            Deadline("uplink", ns_from_s(self.params.heartbeat_timeout_s)),
        )

    @override
    def step(self, inputs: Inputs, act: Activation, /) -> Outputs:
        t_ns, truth = act.t_ns, inputs.truth.value
        position = vec(truth.position) if truth is not None else None
        send = self.receive(inputs.uplink, t_ns, position)
        if act.missed("uplink") and self.heard_mu:
            self.stopped = True
        # A maneuver that came before the first truth has no origin yet: start it here.
        if self.origin is None and position is not None:
            self.origin = position

        actuation: tuple[Actuation, ...] = ()
        if act.ticked("control") and truth is not None:
            actuation = (Actuation(Header(t_ns), self.control(truth)),)
            send.append(state_to_mavlink(self.estimate(truth)))
            send.append(cu_status_to_mavlink(ControlUnitStatus(Header(t_ns), self.executed(), self.done(truth))))
        if act.ticked("heartbeat") or act.started:
            send.append(heartbeat(dialect.MAV_TYPE_GROUND_ROVER))
        self.seq, frames = pack(send, CONTROL_UNIT, self.seq, t_ns)
        return Outputs(frames, actuation)

    def receive(self, frames: tuple[MavlinkFrame, ...], t_ns: int, position: Vec | None) -> list[MavMessage]:
        """Apply the uplink frames. Returns the acks to send.

        `position` is the true position at t_ns: a new maneuver starts there.
        Every copy of a known command is acked; an unknown command gets UNSUPPORTED.
        """
        send: list[MavMessage] = []
        for m in unpack(frames):
            if isinstance(m, Heartbeat):
                self.heard_mu = True
            elif isinstance(m, PositionTarget):
                if (g := guidance_from_mavlink(m, t_ns)) is not None and self.requested is Maneuver.FOLLOW_GUIDANCE:
                    self.setpoint = vec(g.velocity)
            elif isinstance(m, CommandLong):
                brake, request = brake_from_mavlink(m, t_ns), maneuver_from_mavlink(m, t_ns)
                if brake is None and request is None:
                    send.append(ack(m, dialect.MAV_RESULT_UNSUPPORTED))
                    continue
                self.inbox, new = self.inbox.receive(command_id(m))
                if new and brake is not None:
                    self.braking = True
                if new and request is not None and command_id(m) > self.requested_id:  # newest wins
                    self.requested, self.requested_id = Maneuver(request.maneuver), command_id(m)
                    self.origin, self.setpoint = position, (0.0, 0.0)
                send.append(ack(m, dialect.MAV_RESULT_ACCEPTED))
        return send

    def executed(self) -> Maneuver:
        """The maneuver executed: the MU's request, unless not connected yet or stopped."""
        return self.requested if self.heard_mu and not self.stopped else Maneuver.HOLD

    def target(self, truth: VehicleState) -> Vec:
        """The target velocity (m/s, local frame) for the executed maneuver. The brake gives (0, 0)."""
        if self.braking:
            return (0.0, 0.0)
        match self.executed():
            case Maneuver.FOLLOW_GUIDANCE:
                return self.setpoint
            case Maneuver.LEAVE_BASE if self.travelled(truth) < self.params.leave_distance_m:
                return (self.params.leave_speed_mps, 0.0)
            case _:
                return (0.0, 0.0)

    def travelled(self, truth: VehicleState) -> float:
        """Distance (m) from where the maneuver started. 0.0 if that is not known."""
        return 0.0 if self.origin is None else distance(vec(truth.position), self.origin)

    def done(self, truth: VehicleState) -> bool:
        """The `done` flag of ControlUnitStatus: LEAVE_BASE driven and stopped, or PARK stopped. Else False."""
        stopped = norm(vec(truth.velocity)) < STOPPED_MPS
        match self.executed():
            case Maneuver.LEAVE_BASE:
                return stopped and self.travelled(truth) >= self.params.leave_distance_m
            case Maneuver.PARK:
                return stopped
            case _:
                return False

    def control(self, truth: VehicleState) -> Vec:
        """The acceleration (m/s^2): proportional on velocity error, limited to max_accel (brake_decel when braking)."""
        target, velocity = self.target(truth), vec(truth.velocity)
        error = (target[0] - velocity[0], target[1] - velocity[1])
        limit = self.params.brake_decel_mps2 if self.braking else self.params.max_accel_mps2
        return clamp_norm((self.params.gain_per_s * error[0], self.params.gain_per_s * error[1]), limit)

    def estimate(self, truth: VehicleState) -> VehicleState:
        """The state sent to the MU: the truth plus seeded Gaussian noise, with the truth's stamp."""
        r = rng(self.params.seed, ESTIMATE_NOISE, truth.header.stamp_ns)
        p, v = self.params.position_noise_m, self.params.velocity_noise_mps
        return VehicleState(
            Header(truth.header.stamp_ns),
            (truth.position[0] + r.gauss(0.0, p), truth.position[1] + r.gauss(0.0, p)),
            (truth.velocity[0] + r.gauss(0.0, v), truth.velocity[1] + r.gauss(0.0, v)),
        )
