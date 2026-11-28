"""Operator bridge (MU side): operator commands in, telemetry out (docs/bridges.md).

The operator link is lossy and slow (about-larry.md R-I-02):
- Commands (COMMAND_LONG LARRY_CMD_*) carry an ID. Every copy is acknowledged
  (the ack may be lost, and then the operator retries), but each ID is put on
  the bus (`commands`) only once.
- Telemetry is latest-value, every `telemetry_s`: LOCAL_POSITION_NED (the
  latest vehicle state) and LARRY_STATUS (phase, health, last command, nearest
  obstacle). A lost telemetry message is simply replaced by the next one.
- HEARTBEAT both ways (R-I-03). On operator link loss the MU continues its task
  (about-larry §5): nothing to do here; the state machine (step 5) reads it.

The acknowledgement means "received by the mission unit", not "done". Until
the state machine exists (step 5) there is no phase, so LARRY_STATUS reports
LARRY_PHASE_UNKNOWN and every known command is ACCEPTED.
"""

import math
from dataclasses import dataclass, field
from typing import Annotated, final, override

from larry.clock import Time
from larry.mavlink import dialect
from larry.mavlink.codec import MISSION_UNIT, MavMessage, pack, unpack
from larry.mavlink.reliable import Inbox, Liveness, every, seconds
from larry.mavlink.translate import CommandLong, Heartbeat, ack, heartbeat, operator_from_mavlink, state_to_mavlink, status
from larry.messages import BrakeCommand, Distance, MavlinkFrame, OperatorCommand, State
from larry.node import AbstractNode
from larry.nodes.cu_bridge import LINK_DEPTH
from larry.ports import StreamIn, StreamOut
from larry.registry import register


@dataclass(frozen=True)
class Inputs:
    uplink: Annotated[tuple[MavlinkFrame, ...], StreamIn(MavlinkFrame, depth=LINK_DEPTH)]
    vehicle_state: Annotated[tuple[State, ...], StreamIn(State)]
    distance: Annotated[tuple[Distance, ...], StreamIn(Distance)]
    brake: Annotated[tuple[BrakeCommand, ...], StreamIn(BrakeCommand)]


@dataclass(frozen=True)
class Outputs:
    downlink: Annotated[tuple[MavlinkFrame, ...], StreamOut(MavlinkFrame)] = ()
    commands: Annotated[tuple[OperatorCommand, ...], StreamOut(OperatorCommand)] = ()


@dataclass(frozen=True)
class BridgeState:
    seq: int = 0
    inbox: Inbox = field(default_factory=Inbox)
    operator: Liveness = field(default_factory=Liveness)
    last_command_id: int = 0
    vehicle: State | None = None  # latest values, for telemetry
    obstacle_m: float = math.nan
    braking: bool = False
    last_heartbeat: Time | None = None
    last_telemetry: Time | None = None


@register("bridge.operator")
@final
@dataclass(frozen=True, slots=True)
class OperatorBridge(AbstractNode[BridgeState, Inputs, Outputs]):
    heartbeat_s: float = 1.0
    telemetry_s: float = 1.0
    name: str = "operator_bridge"

    @override
    def init(self) -> BridgeState:
        return BridgeState()

    @override
    def step(self, state: BridgeState, inputs: Inputs, t: Time, /) -> tuple[BridgeState, Outputs]:
        inbox, operator, last_id = state.inbox, state.operator, state.last_command_id
        send: list[MavMessage] = []
        commands: list[OperatorCommand] = []
        for m in unpack(inputs.uplink):
            if isinstance(m, Heartbeat):
                operator = operator.heard(t)
            elif isinstance(m, CommandLong):
                cmd = operator_from_mavlink(m, t)
                if cmd is None:
                    send.append(ack(m, dialect.MAV_RESULT_UNSUPPORTED))
                    continue
                inbox, new = inbox.receive(cmd.command_id)
                if new:
                    commands.append(cmd)
                    last_id = cmd.command_id
                send.append(ack(m, dialect.MAV_RESULT_ACCEPTED))

        vehicle = inputs.vehicle_state[-1] if inputs.vehicle_state else state.vehicle
        obstacle = inputs.distance[-1].distance_in_meters if inputs.distance else state.obstacle_m
        braking = state.braking or any(b.engaged for b in inputs.brake)

        last_heartbeat, last_telemetry = state.last_heartbeat, state.last_telemetry
        if every(last_heartbeat, t, seconds(self.heartbeat_s)):
            send.append(heartbeat(dialect.MAV_TYPE_ONBOARD_CONTROLLER))
            last_heartbeat = t
        if every(last_telemetry, t, seconds(self.telemetry_s)):
            if vehicle is not None:
                send.append(state_to_mavlink(vehicle))
            health = dialect.LARRY_HEALTH_BRAKE_ENGAGED if braking else 0
            send.append(status(t, phase=dialect.LARRY_PHASE_UNKNOWN, health=health, last_command_id=last_id, obstacle_m=obstacle))
            last_telemetry = t

        seq, frames = pack(send, MISSION_UNIT, state.seq, t)
        new_state = BridgeState(seq, inbox, operator, last_id, vehicle, obstacle, braking, last_heartbeat, last_telemetry)
        return new_state, Outputs(downlink=frames, commands=tuple(commands))
