"""Control-unit bridge (MU side): Larry's services <-> MAVLink frames (docs/bridges.md).

A pure node like any other. Its link ports (`uplink`, `downlink`) carry
MAVLink frames as messages; whatever carries the frames (a link model in
sim, UDP on the vehicle) is not this node's business.

| Trigger                     | Does                                                          |
|-----------------------------|---------------------------------------------------------------|
| OnWrite guidance            | SET_POSITION_TARGET_LOCAL_NED (latest setpoint)               |
| OnWrite brake               | COMMAND_LONG LARRY_CMD_EMERGENCY_BRAKE, retried until acked    |
| OnWrite maneuver (State)    | COMMAND_LONG LARRY_CMD_MANEUVER when it changes, retried       |
| OnWrite downlink            | LOCAL_POSITION_NED -> vehicle_state; LARRY_CU_STATUS -> cu_status; acks; heartbeats |
| Deadline downlink           | no frame for `link_timeout_s`: cu_link not connected (about-larry.md §5) |
| Every heartbeat_s           | HEARTBEAT (R-I-03)                                            |
| wake-up (`wake_at_ns`)      | the next retry of an unacknowledged command                   |
"""

from dataclasses import dataclass, field
from typing import Annotated, final, override

from larry.core.clock import ns_from_s
from larry.mavlink import dialect
from larry.mavlink.codec import CONTROL_UNIT, LINK_DEPTH, MISSION_UNIT, MavMessage, pack, unpack
from larry.mavlink.reliable import Outbox
from larry.mavlink.translate import (
    CommandAck,
    CuStatus,
    Heartbeat,
    LocalPosition,
    brake_params,
    command_id,
    cu_status_from_mavlink,
    guidance_to_mavlink,
    heartbeat,
    maneuver_params,
    state_from_mavlink,
)
from larry.messages import (
    BrakeCommand,
    ControlUnitStatus,
    Guidance,
    Header,
    LinkStatus,
    Maneuver,
    ManeuverRequest,
    MavlinkFrame,
    VehicleState,
)
from larry.core.node import AbstractWakingNode
from larry.core.ports import Latest, StateIn, StateOut, StreamIn, StreamOut
from larry.core.registry import register
from larry.core.triggers import Activation, Deadline, Every, OnWrite, Triggers


@final
@dataclass(frozen=True, slots=True)
class Inputs:
    guidance: Annotated[tuple[Guidance, ...], StreamIn(Guidance)]
    """Velocity setpoints from the trajectory. Only the latest is sent."""
    brake: Annotated[tuple[BrakeCommand, ...], StreamIn(BrakeCommand)]
    """From the emergency brake. Each engaged command becomes one reliable COMMAND_LONG."""
    maneuver: Annotated[Latest[ManeuverRequest], StateIn(ManeuverRequest)]
    """From the mission: the maneuver the CU must execute (the authority handover)."""
    downlink: Annotated[tuple[MavlinkFrame, ...], StreamIn(MavlinkFrame, depth=LINK_DEPTH)]
    """Frames from the control unit."""


@final
@dataclass(frozen=True, slots=True)
class Outputs:
    uplink: Annotated[tuple[MavlinkFrame, ...], StreamOut(MavlinkFrame)] = ()
    """Frames to the control unit."""
    vehicle_state: Annotated[VehicleState | None, StateOut(VehicleState)] = None
    """The latest LOCAL_POSITION_NED of this step (local frame). None: none received."""
    cu_status: Annotated[ControlUnitStatus | None, StateOut(ControlUnitStatus)] = None
    """Written only when (maneuver, done) changes."""
    cu_link: Annotated[LinkStatus | None, StateOut(LinkStatus)] = None
    """Written only when the link goes up or down."""


@final
@dataclass(frozen=True, slots=True)
class Params:
    """The params of `ControlUnitBridge` (config sets them; frozen: `step` reads them only)."""

    heartbeat_s: float = 1.0
    retry_s: float = 0.3
    link_timeout_s: float = 3.0


@register("bridge.control_unit")
@final
@dataclass(slots=True)
class ControlUnitBridge(AbstractWakingNode[Params, Inputs, Outputs]):
    """The MU end of the control-unit link (R-F-02, R-F-03, R-F-04, R-I-01..03).

    The module docstring maps each trigger to what it does. One step: read the
    downlink, queue new commands, send guidance + due commands + heartbeat,
    and write the State outputs that changed.
    """

    name: str = "cu_bridge"
    params: Params = field(default_factory=Params)

    # --- state ---
    seq: int = field(default=0, init=False)
    """The next MAVLink sequence number (0..255)."""
    outbox: Outbox = field(default_factory=Outbox, init=False)
    """Brake and maneuver commands waiting for their ack."""
    maneuver: Maneuver | None = field(default=None, init=False)
    """The last maneuver put in the outbox."""
    status: tuple[Maneuver, bool] | None = field(default=None, init=False)
    """The last cu_status written, without its stamp."""
    connected: bool | None = field(default=None, init=False)
    """The link state last written. None: not heard yet."""

    @override
    def triggers(self) -> Triggers:
        return (
            OnWrite("guidance"),
            OnWrite("brake"),
            OnWrite("maneuver"),
            OnWrite("downlink"),
            Deadline("downlink", ns_from_s(self.params.link_timeout_s)),
            Every(ns_from_s(self.params.heartbeat_s), "heartbeat"),
        )

    @override
    def step(self, inputs: Inputs, act: Activation, /) -> Outputs:
        t_ns = act.t_ns
        connected = self.connected
        vehicle: VehicleState | None = None
        status: ControlUnitStatus | None = None
        # 1. Downlink: the latest state and status win; an ack ends its command's retries.
        for m in unpack(inputs.downlink):
            if isinstance(m, Heartbeat):
                connected = True
            elif isinstance(m, LocalPosition):
                vehicle = state_from_mavlink(m, t_ns)
            elif isinstance(m, CuStatus):
                status = cu_status_from_mavlink(m, t_ns) or status
            elif isinstance(m, CommandAck):
                self.outbox = self.outbox.acked(command_id(m))
        if act.missed("downlink") and connected:
            connected = False

        # 2. New commands go into the outbox; `due` below sends them at once.
        for b in inputs.brake:
            if b.engaged:
                self.outbox, _ = self.outbox.submit(*brake_params(b), t_ns)
        request = inputs.maneuver.value
        if request is not None and request.maneuver != self.maneuver:  # a handover: send once, reliably
            self.outbox, _ = self.outbox.submit(*maneuver_params(request), t_ns)
            self.maneuver = Maneuver(request.maneuver)

        # 3. Uplink: the latest setpoint only (older ones are obsolete), then commands, then a heartbeat.
        send: list[MavMessage] = [guidance_to_mavlink(g, CONTROL_UNIT) for g in inputs.guidance[-1:]]
        self.outbox, commands = self.outbox.due(t_ns, ns_from_s(self.params.retry_s), CONTROL_UNIT)
        send += commands
        if act.ticked("heartbeat") or act.started:
            send.append(heartbeat(dialect.MAV_TYPE_ONBOARD_CONTROLLER))
        self.seq, frames = pack(send, MISSION_UNIT, self.seq, t_ns)

        # 4. State outputs, only on change. `key` drops the stamp, so a repeated status is not a change.
        key = (Maneuver(status.maneuver), status.done) if status is not None else self.status
        out = Outputs(
            uplink=frames,
            vehicle_state=vehicle,
            cu_status=status if status is not None and key != self.status else None,
            cu_link=LinkStatus(Header(t_ns), connected) if connected is not None and connected != self.connected else None,
        )
        self.status, self.connected = key, connected
        return out

    @override
    def wake_at_ns(self) -> int | None:
        """The next retry of an unacknowledged command. None: nothing pending.

        Every pending retry is after the last step: `Outbox.due` rescheduled the ones it sent.
        """
        return min((p.due_ns for p in self.outbox.pending), default=None)
