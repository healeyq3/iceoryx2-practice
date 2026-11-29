"""Operator bridge (MU side): operator commands in, telemetry out (docs/bridges.md).

The operator link is lossy and slow (about-larry.md R-I-02).

- Commands (COMMAND_LONG LARRY_CMD_*) carry an ID. A new ID becomes one
  request to the mission state machine (`commands`, a Request client). The
  verdict comes back as the reply, in the same instant; the bridge acks with
  it: ACCEPTED, DENIED, or TEMPORARILY_REJECTED (valid later; the operator
  retries, and the retry is judged again). A retransmitted copy is re-acked
  with the stored verdict; while a verdict is pending, the bridge is silent
  (larry.mavlink.reliable.Replies).
- Telemetry is latest-value, every `telemetry_s`: LOCAL_POSITION_NED and
  LARRY_STATUS (phase, health, progress, last answered command, nearest
  obstacle). A lost telemetry message is replaced by the next one.
- HEARTBEAT both ways (R-I-03). No frame for `link_timeout_s`: operator_link
  not connected. The mission continues and holds at the end of its task
  (about-larry.md §5): every phase that waits for the operator holds.
"""

import math
from dataclasses import dataclass, field
from typing import Annotated, final, override

from larry.clock import seconds
from larry.mavlink import dialect
from larry.mavlink.codec import MISSION_UNIT, MavMessage, pack, unpack
from larry.mavlink.reliable import Replies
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
from larry.messages import (
    CommandResult,
    CommandVerdict,
    Header,
    LinkStatus,
    MavlinkFrame,
    Mission,
    Obstacle,
    OperatorCommand,
    Phase,
    VehicleState,
)
from larry.node import AbstractNode
from larry.nodes.cu_bridge import LINK_DEPTH
from larry.ports import Latest, Outgoing, ReplyIn, RequestOut, Response, StateIn, StateOut, StreamIn, StreamOut
from larry.registry import register
from larry.triggers import Activation, Deadline, Every, OnWrite, Triggers


@final
@dataclass(frozen=True, slots=True)
class Inputs:
    uplink: Annotated[tuple[MavlinkFrame, ...], StreamIn(MavlinkFrame, depth=LINK_DEPTH)]
    verdicts: Annotated[tuple[Response[CommandVerdict], ...], ReplyIn(CommandVerdict)]
    mission: Annotated[Latest[Mission], StateIn(Mission)]
    vehicle_state: Annotated[Latest[VehicleState], StateIn(VehicleState)]
    obstacle: Annotated[Latest[Obstacle], StateIn(Obstacle)]


@final
@dataclass(frozen=True, slots=True)
class Outputs:
    downlink: Annotated[tuple[MavlinkFrame, ...], StreamOut(MavlinkFrame)] = ()
    commands: Annotated[tuple[Outgoing[OperatorCommand], ...], RequestOut(OperatorCommand, CommandVerdict)] = ()
    operator_link: Annotated[LinkStatus | None, StateOut(LinkStatus)] = None


@final
@dataclass(frozen=True, slots=True)
class BridgeState:
    seq: int = 0  # MAVLink sequence number
    request_seq: int = 0  # the last request sent to the mission
    replies: Replies = field(default_factory=Replies)
    last_answered: int = 0  # command ID, for LARRY_STATUS
    connected: bool | None = None  # None: not heard yet


@register("bridge.operator")
@final
@dataclass(frozen=True, slots=True)
class OperatorBridge(AbstractNode[BridgeState, Inputs, Outputs]):
    heartbeat_s: float = 1.0
    telemetry_s: float = 1.0
    link_timeout_s: float = 5.0
    name: str = "operator_bridge"

    @override
    def init(self) -> BridgeState:
        return BridgeState()

    @override
    def triggers(self) -> Triggers:
        return (
            OnWrite("uplink"),
            OnWrite("verdicts"),
            Deadline("uplink", seconds(self.link_timeout_s)),
            Every(seconds(self.heartbeat_s), "heartbeat"),
            Every(seconds(self.telemetry_s), "telemetry"),
        )

    @override
    def step(self, state: BridgeState, inputs: Inputs, act: Activation, /) -> tuple[BridgeState, Outputs]:
        t = act.t
        replies, connected, last_answered, request_seq = state.replies, state.connected, state.last_answered, state.request_seq
        send: list[MavMessage] = []
        for v in inputs.verdicts:
            replies, reply = replies.answer(v.response.command_id, RESULTS[CommandResult(v.response.result)])
            send += [reply] if reply is not None else []
            last_answered = v.response.command_id

        requests: list[Outgoing[OperatorCommand]] = []
        for m in unpack(inputs.uplink):
            if isinstance(m, Heartbeat):
                connected = True
            elif isinstance(m, CommandLong):
                cmd = operator_from_mavlink(m, t)
                if cmd is None:
                    send.append(ack(m, dialect.MAV_RESULT_UNSUPPORTED))
                    continue
                replies, deliver, reply = replies.receive(m)
                if deliver:
                    request_seq += 1
                    requests.append(Outgoing(request_seq, cmd))
                send += [reply] if reply is not None else []
        if act.missed("uplink") and connected:
            connected = False

        if act.ticked("heartbeat") or act.started:
            send.append(heartbeat(dialect.MAV_TYPE_ONBOARD_CONTROLLER))
        if act.ticked("telemetry"):
            if (v := inputs.vehicle_state.value) is not None:
                send.append(state_to_mavlink(v))
            send.append(self.status(inputs.mission.value, inputs.obstacle.value, last_answered, t))

        seq, frames = pack(send, MISSION_UNIT, state.seq, t)
        link = LinkStatus(Header(t), connected) if connected is not None and connected != state.connected else None
        new_state = BridgeState(seq, request_seq, replies, last_answered, connected)
        return new_state, Outputs(frames, tuple(requests), link)

    def status(self, mission: Mission | None, obstacle: Obstacle | None, last_answered: int, t: int) -> MavMessage:
        obstacle_m = obstacle.distance_m if obstacle is not None else math.nan
        if mission is None:
            return status(t, phase=dialect.LARRY_PHASE_UNKNOWN, health=0, last_command_id=last_answered, obstacle_m=obstacle_m)
        return status(
            t,
            phase=PHASES[Phase(mission.phase)],
            health=health_to_mavlink(mission.health),
            last_command_id=last_answered,
            obstacle_m=obstacle_m,
            progress=mission.progress,
        )
