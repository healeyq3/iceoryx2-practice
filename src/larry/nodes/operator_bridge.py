"""Operator bridge (MU side): operator commands in, telemetry out (docs/bridges.md).

The operator link is lossy and slow (about-larry.md R-I-02):
- Commands (COMMAND_LONG LARRY_CMD_*) carry an ID. The bridge puts each new ID
  on the bus (`commands`) once. The state machine judges it and answers on
  `verdicts`; the bridge then acks with that verdict (E-14): ACCEPTED, DENIED,
  or TEMPORARILY_REJECTED ("valid later": the operator retries, and the retry
  is delivered again; E-15). A retransmitted copy is re-acked with the stored
  verdict; while the verdict is pending, the bridge stays silent
  (larry.mavlink.reliable.Replies).
- Telemetry is latest-value, every `telemetry_s`: LOCAL_POSITION_NED (the
  latest vehicle state) and LARRY_STATUS (phase, health, progress, last
  accepted command, nearest obstacle from the fused picture). A lost telemetry
  message is simply replaced by the next one.
- HEARTBEAT both ways (R-I-03). On operator link loss the MU continues its task
  and holds at its end (about-larry §5): the phases already do this, because
  every phase that waits for the operator holds the vehicle.
"""

import math
from dataclasses import dataclass, field
from typing import Annotated, final, override

from larry.clock import Time
from larry.mavlink import dialect
from larry.mavlink.codec import MISSION_UNIT, MavMessage, pack, unpack
from larry.mavlink.reliable import Liveness, Replies, every, seconds
from larry.mavlink.translate import (
    PHASES,
    RESULTS,
    CommandLong,
    Heartbeat,
    ack,
    health_to_mavlink,
    heartbeat,
    operator_from_mavlink,
    state_to_mavlink,
    status,
)
from larry.messages import CommandResult, CommandVerdict, MavlinkFrame, Mission, Obstacle, OperatorCommand, Phase, State
from larry.node import AbstractNode
from larry.nodes.cu_bridge import LINK_DEPTH
from larry.ports import StreamIn, StreamOut
from larry.registry import register


@dataclass(frozen=True)
class Inputs:
    uplink: Annotated[tuple[MavlinkFrame, ...], StreamIn(MavlinkFrame, depth=LINK_DEPTH)]
    vehicle_state: Annotated[tuple[State, ...], StreamIn(State)]
    mission: Annotated[tuple[Mission, ...], StreamIn(Mission)]
    obstacle: Annotated[tuple[Obstacle, ...], StreamIn(Obstacle)]
    verdicts: Annotated[tuple[CommandVerdict, ...], StreamIn(CommandVerdict)]


@dataclass(frozen=True)
class Outputs:
    downlink: Annotated[tuple[MavlinkFrame, ...], StreamOut(MavlinkFrame)] = ()
    commands: Annotated[tuple[OperatorCommand, ...], StreamOut(OperatorCommand)] = ()


@dataclass(frozen=True)
class BridgeState:
    seq: int = 0
    replies: Replies = field(default_factory=Replies)
    operator: Liveness = field(default_factory=Liveness)
    vehicle: State | None = None  # latest values, for telemetry
    mission: Mission | None = None
    obstacle_m: float = math.nan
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
        replies, operator = state.replies, state.operator
        send: list[MavMessage] = []
        for v in inputs.verdicts:
            replies, reply = replies.answer(v.command_id, RESULTS[CommandResult(v.result)])
            send += [reply] if reply is not None else []

        commands: list[OperatorCommand] = []
        for m in unpack(inputs.uplink):
            if isinstance(m, Heartbeat):
                operator = operator.heard(t)
            elif isinstance(m, CommandLong):
                cmd = operator_from_mavlink(m, t)
                if cmd is None:
                    send.append(ack(m, dialect.MAV_RESULT_UNSUPPORTED))
                    continue
                replies, deliver, reply = replies.receive(m)
                commands += [cmd] if deliver else []
                send += [reply] if reply is not None else []

        vehicle = inputs.vehicle_state[-1] if inputs.vehicle_state else state.vehicle
        mission = inputs.mission[-1] if inputs.mission else state.mission
        obstacle = inputs.obstacle[-1].distance_in_meters if inputs.obstacle else state.obstacle_m

        last_heartbeat, last_telemetry = state.last_heartbeat, state.last_telemetry
        if every(last_heartbeat, t, seconds(self.heartbeat_s)):
            send.append(heartbeat(dialect.MAV_TYPE_ONBOARD_CONTROLLER))
            last_heartbeat = t
        if every(last_telemetry, t, seconds(self.telemetry_s)):
            if vehicle is not None:
                send.append(state_to_mavlink(vehicle))
            send.append(self.status(mission, obstacle, t))
            last_telemetry = t

        seq, frames = pack(send, MISSION_UNIT, state.seq, t)
        new_state = BridgeState(seq, replies, operator, vehicle, mission, obstacle, last_heartbeat, last_telemetry)
        return new_state, Outputs(downlink=frames, commands=tuple(commands))

    def status(self, mission: Mission | None, obstacle_m: float, t: Time) -> MavMessage:
        if mission is None:
            return status(t, phase=dialect.LARRY_PHASE_UNKNOWN, health=0, last_command_id=0, obstacle_m=obstacle_m)
        return status(
            t,
            phase=PHASES[Phase(mission.phase)],
            health=health_to_mavlink(mission.health),
            last_command_id=mission.last_command_id,
            obstacle_m=obstacle_m,
            progress=mission.progress,
        )
