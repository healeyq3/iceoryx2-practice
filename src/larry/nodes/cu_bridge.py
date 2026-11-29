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
| WakeAt                      | the next retry of an unacknowledged command                   |
"""

from dataclasses import dataclass, field
from typing import Annotated, final, override

from larry.clock import Time, seconds
from larry.mavlink import dialect
from larry.mavlink.codec import CONTROL_UNIT, MISSION_UNIT, MavMessage, pack, unpack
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
from larry.node import AbstractNode
from larry.ports import Latest, StateIn, StateOut, StreamIn, StreamOut, WakeAt
from larry.registry import register
from larry.triggers import Activation, Deadline, Every, OnWrite, Triggers

LINK_DEPTH = 32  # frames a link input buffers between two steps


@final
@dataclass(frozen=True, slots=True)
class Inputs:
    guidance: Annotated[tuple[Guidance, ...], StreamIn(Guidance)]
    brake: Annotated[tuple[BrakeCommand, ...], StreamIn(BrakeCommand)]
    maneuver: Annotated[Latest[ManeuverRequest], StateIn(ManeuverRequest)]
    downlink: Annotated[tuple[MavlinkFrame, ...], StreamIn(MavlinkFrame, depth=LINK_DEPTH)]


@final
@dataclass(frozen=True, slots=True)
class Outputs:
    uplink: Annotated[tuple[MavlinkFrame, ...], StreamOut(MavlinkFrame)] = ()
    vehicle_state: Annotated[VehicleState | None, StateOut(VehicleState)] = None
    cu_status: Annotated[ControlUnitStatus | None, StateOut(ControlUnitStatus)] = None
    cu_link: Annotated[LinkStatus | None, StateOut(LinkStatus)] = None
    wake: Annotated[Time | None, WakeAt()] = None


@final
@dataclass(frozen=True, slots=True)
class BridgeState:
    seq: int = 0
    outbox: Outbox = field(default_factory=Outbox)
    maneuver: Maneuver | None = None  # the last maneuver put in the outbox
    status: tuple[Maneuver, bool] | None = None  # the last cu_status written
    connected: bool | None = None  # None: not heard yet


@register("bridge.control_unit")
@final
@dataclass(frozen=True, slots=True)
class ControlUnitBridge(AbstractNode[BridgeState, Inputs, Outputs]):
    heartbeat_s: float = 1.0
    retry_s: float = 0.3
    link_timeout_s: float = 3.0
    name: str = "cu_bridge"

    @override
    def init(self) -> BridgeState:
        return BridgeState()

    @override
    def triggers(self) -> Triggers:
        return (
            OnWrite("guidance"),
            OnWrite("brake"),
            OnWrite("maneuver"),
            OnWrite("downlink"),
            Deadline("downlink", seconds(self.link_timeout_s)),
            Every(seconds(self.heartbeat_s), "heartbeat"),
        )

    @override
    def step(self, state: BridgeState, inputs: Inputs, act: Activation, /) -> tuple[BridgeState, Outputs]:
        t = act.t
        outbox, connected = state.outbox, state.connected
        vehicle: VehicleState | None = None
        status: ControlUnitStatus | None = None
        for m in unpack(inputs.downlink):
            if isinstance(m, Heartbeat):
                connected = True
            elif isinstance(m, LocalPosition):
                vehicle = state_from_mavlink(m, t)
            elif isinstance(m, CuStatus):
                status = cu_status_from_mavlink(m, t) or status
            elif isinstance(m, CommandAck):
                outbox = outbox.acked(command_id(m))
        if act.missed("downlink") and connected:
            connected = False

        for b in inputs.brake:
            if b.engaged:
                outbox, _ = outbox.submit(*brake_params(b), t)
        maneuver = state.maneuver
        request = inputs.maneuver.value
        if request is not None and request.maneuver != maneuver:  # a handover: send once, reliably
            outbox, _ = outbox.submit(*maneuver_params(request), t)
            maneuver = Maneuver(request.maneuver)

        send: list[MavMessage] = [guidance_to_mavlink(g, CONTROL_UNIT) for g in inputs.guidance[-1:]]
        outbox, commands = outbox.due(t, seconds(self.retry_s), CONTROL_UNIT)
        send += commands
        if act.ticked("heartbeat") or act.started:
            send.append(heartbeat(dialect.MAV_TYPE_ONBOARD_CONTROLLER))
        seq, frames = pack(send, MISSION_UNIT, state.seq, t)

        key = (Maneuver(status.maneuver), status.done) if status is not None else state.status
        out = Outputs(
            uplink=frames,
            vehicle_state=vehicle,
            cu_status=status if status is not None and key != state.status else None,
            cu_link=LinkStatus(Header(t), connected) if connected is not None and connected != state.connected else None,
            wake=min((p.due for p in outbox.pending), default=None),
        )
        return BridgeState(seq, outbox, maneuver, key, connected), out
