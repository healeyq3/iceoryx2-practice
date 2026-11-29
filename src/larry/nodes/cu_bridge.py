"""Control-unit bridge (MU side): larry services <-> MAVLink frames (docs/bridges.md).

A pure step function like any node. Its link ports (`uplink`, `downlink`) carry
MAVLink frames; the runner wires them to a UDP link (free-running) or to the
in-process bus (lockstep). The node never touches a socket.

- guidance -> SET_POSITION_TARGET_LOCAL_NED, each tick a setpoint arrives.
- brake -> COMMAND_LONG LARRY_CMD_EMERGENCY_BRAKE, retried until COMMAND_ACK.
- maneuver (authority handover, docs/mission.md) -> COMMAND_LONG
  LARRY_CMD_MANEUVER, when the requested maneuver changes; retried until acked.
- downlink LOCAL_POSITION_NED -> vehicle_state (R-F-02); LARRY_CU_STATUS ->
  cu_status (the control unit's maneuver: the handover acknowledgement).
- HEARTBEAT out every `heartbeat_s`; the control unit's heartbeats tracked in
  `State.cu` (R-I-03). On link loss the vehicle state goes stale, and the
  planner holds position (about-larry §5).
"""

from dataclasses import dataclass, field
from typing import Annotated, final, override

from larry.clock import Time
from larry.mavlink import dialect
from larry.mavlink.codec import CONTROL_UNIT, MISSION_UNIT, MavMessage, pack, unpack
from larry.mavlink.reliable import Liveness, Outbox, every, seconds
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
from larry.messages import BrakeCommand, ControlUnitStatus, Guidance, Maneuver, ManeuverRequest, MavlinkFrame, State
from larry.node import AbstractNode
from larry.ports import StreamIn, StreamOut
from larry.registry import register

LINK_DEPTH = 32  # frames per tick a link port buffers


@dataclass(frozen=True)
class Inputs:
    guidance: Annotated[tuple[Guidance, ...], StreamIn(Guidance)]
    brake: Annotated[tuple[BrakeCommand, ...], StreamIn(BrakeCommand)]
    maneuver: Annotated[tuple[ManeuverRequest, ...], StreamIn(ManeuverRequest)]
    downlink: Annotated[tuple[MavlinkFrame, ...], StreamIn(MavlinkFrame, depth=LINK_DEPTH)]


@dataclass(frozen=True)
class Outputs:
    uplink: Annotated[tuple[MavlinkFrame, ...], StreamOut(MavlinkFrame)] = ()
    vehicle_state: Annotated[tuple[State, ...], StreamOut(State)] = ()
    cu_status: Annotated[tuple[ControlUnitStatus, ...], StreamOut(ControlUnitStatus)] = ()


@dataclass(frozen=True)
class BridgeState:
    seq: int = 0
    outbox: Outbox = field(default_factory=Outbox)
    last_heartbeat: Time | None = None
    cu: Liveness = field(default_factory=Liveness)
    maneuver: Maneuver | None = None  # the last maneuver submitted to the outbox


@register("bridge.control_unit")
@final
@dataclass(frozen=True, slots=True)
class ControlUnitBridge(AbstractNode[BridgeState, Inputs, Outputs]):
    heartbeat_s: float = 1.0
    retry_s: float = 0.3
    name: str = "cu_bridge"

    @override
    def init(self) -> BridgeState:
        return BridgeState()

    @override
    def step(self, state: BridgeState, inputs: Inputs, t: Time, /) -> tuple[BridgeState, Outputs]:
        outbox, cu = state.outbox, state.cu
        vehicle: list[State] = []
        status: list[ControlUnitStatus] = []
        for m in unpack(inputs.downlink):
            if isinstance(m, Heartbeat):
                cu = cu.heard(t)
            elif isinstance(m, LocalPosition):
                vehicle.append(state_from_mavlink(m, t))
            elif isinstance(m, CuStatus):
                if (s := cu_status_from_mavlink(m, t)) is not None:
                    status.append(s)
            elif isinstance(m, CommandAck):
                outbox = outbox.acked(command_id(m))

        for b in inputs.brake:
            if b.engaged:
                outbox, _ = outbox.submit(*brake_params(b), t)
        maneuver = state.maneuver
        for r in inputs.maneuver[-1:]:
            if r.maneuver != maneuver:  # a handover: send once, reliably
                outbox, _ = outbox.submit(*maneuver_params(r), t)
                maneuver = Maneuver(r.maneuver)

        send: list[MavMessage] = [guidance_to_mavlink(g, CONTROL_UNIT) for g in inputs.guidance[-1:]]
        outbox, commands = outbox.due(t, seconds(self.retry_s), CONTROL_UNIT)
        send += commands
        last_heartbeat = state.last_heartbeat
        if every(last_heartbeat, t, seconds(self.heartbeat_s)):
            send.append(heartbeat(dialect.MAV_TYPE_ONBOARD_CONTROLLER))
            last_heartbeat = t

        seq, frames = pack(send, MISSION_UNIT, state.seq, t)
        new_state = BridgeState(seq, outbox, last_heartbeat, cu, maneuver)
        return new_state, Outputs(uplink=frames, vehicle_state=tuple(vehicle), cu_status=tuple(status[-1:]))
