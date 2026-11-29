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

from larry.core.clock import ns_from_s
from larry.mavlink import dialect
from larry.mavlink.codec import LINK_DEPTH, MISSION_UNIT, MavMessage, pack, unpack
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
    status as larry_status,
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
from larry.core.node import AbstractNode
from larry.core.ports import Latest, Outgoing, ReplyIn, RequestOut, Response, StateIn, StateOut, StreamIn, StreamOut
from larry.core.registry import register
from larry.core.triggers import Activation, Deadline, Every, OnWrite, Triggers


@final
@dataclass(frozen=True, slots=True)
class Inputs:
    uplink: Annotated[tuple[MavlinkFrame, ...], StreamIn(MavlinkFrame, depth=LINK_DEPTH)]
    """Frames from the operator."""
    verdicts: Annotated[tuple[Response[CommandVerdict], ...], ReplyIn(CommandVerdict)]
    """The mission's replies to this bridge's `commands` requests."""
    mission: Annotated[Latest[Mission], StateIn(Mission)]
    """For LARRY_STATUS telemetry."""
    vehicle_state: Annotated[Latest[VehicleState], StateIn(VehicleState)]
    """For LOCAL_POSITION_NED telemetry."""
    obstacle: Annotated[Latest[Obstacle], StateIn(Obstacle)]
    """For the obstacle distance in LARRY_STATUS."""


@final
@dataclass(frozen=True, slots=True)
class Outputs:
    downlink: Annotated[tuple[MavlinkFrame, ...], StreamOut(MavlinkFrame)] = ()
    """Frames to the operator: acks, heartbeats, telemetry."""
    commands: Annotated[tuple[Outgoing[OperatorCommand], ...], RequestOut(OperatorCommand, CommandVerdict)] = ()
    """One request to the mission per new command ID."""
    operator_link: Annotated[LinkStatus | None, StateOut(LinkStatus)] = None
    """Written only when the link goes up or down."""


@final
@dataclass(frozen=True, slots=True)
class Params:
    """The params of `OperatorBridge` (config sets them; frozen: `step` reads them only)."""

    heartbeat_s: float = 1.0
    telemetry_s: float = 1.0
    link_timeout_s: float = 5.0


@register("bridge.operator")
@final
@dataclass(slots=True)
class OperatorBridge(AbstractNode[Params, Inputs, Outputs]):
    """The MU end of the operator link (R-F-06, R-F-07, R-I-01..03); see the module docstring.

    Triggers: OnWrite uplink and verdicts, Deadline uplink, Every heartbeat and telemetry.
    One step: ack the verdicts that came back, turn new commands into requests,
    then send heartbeat and telemetry when their periods tick.
    """

    name: str = "operator_bridge"
    params: Params = field(default_factory=Params)

    # --- state ---
    seq: int = field(default=0, init=False)
    """The next MAVLink sequence number (0..255)."""
    request_seq: int = field(default=0, init=False)
    """The seq of the last request sent to the mission."""
    replies: Replies = field(default_factory=Replies, init=False)
    """Command dedupe and the verdicts awaited from the mission (larry.mavlink.reliable)."""
    last_answered: int = field(default=0, init=False)
    """The last command ID answered, for LARRY_STATUS."""
    connected: bool | None = field(default=None, init=False)
    """The link state last written. None: not heard yet."""

    @override
    def triggers(self) -> Triggers:
        return (
            OnWrite("uplink"),
            OnWrite("verdicts"),
            Deadline("uplink", ns_from_s(self.params.link_timeout_s)),
            Every(ns_from_s(self.params.heartbeat_s), "heartbeat"),
            Every(ns_from_s(self.params.telemetry_s), "telemetry"),
        )

    @override
    def step(self, inputs: Inputs, act: Activation, /) -> Outputs:
        t_ns = act.t_ns
        connected = self.connected
        send: list[MavMessage] = []
        # Verdicts: the mission's replies to requests this bridge sent earlier in this instant (an earlier wave).
        for v in inputs.verdicts:
            self.replies, reply = self.replies.answer(v.response.command_id, RESULTS[CommandResult(v.response.result)])
            send += [reply] if reply is not None else []
            self.last_answered = v.response.command_id

        requests: list[Outgoing[OperatorCommand]] = []
        for m in unpack(inputs.uplink):
            if isinstance(m, Heartbeat):
                connected = True
            elif isinstance(m, CommandLong):
                cmd = operator_from_mavlink(m, t_ns)
                if cmd is None:
                    send.append(ack(m, dialect.MAV_RESULT_UNSUPPORTED))
                    continue
                self.replies, deliver, reply = self.replies.receive(m)
                if deliver:
                    self.request_seq += 1
                    requests.append(Outgoing(self.request_seq, cmd))
                send += [reply] if reply is not None else []
        if act.missed("uplink") and connected:
            connected = False

        if act.ticked("heartbeat") or act.started:
            send.append(heartbeat(dialect.MAV_TYPE_ONBOARD_CONTROLLER))
        if act.ticked("telemetry"):
            if (v := inputs.vehicle_state.value) is not None:
                send.append(state_to_mavlink(v))
            send.append(self.status(inputs.mission.value, inputs.obstacle.value, self.last_answered, t_ns))

        self.seq, frames = pack(send, MISSION_UNIT, self.seq, t_ns)
        link = LinkStatus(Header(t_ns), connected) if connected is not None and connected != self.connected else None
        self.connected = connected
        return Outputs(frames, tuple(requests), link)

    def status(self, mission: Mission | None, obstacle: Obstacle | None, last_answered: int, t_ns: int) -> MavMessage:
        """The LARRY_STATUS telemetry message at t_ns. No mission yet: phase UNKNOWN. No obstacle picture: NaN."""
        obstacle_m = obstacle.distance_m if obstacle is not None else math.nan
        if mission is None:
            return larry_status(t_ns, phase=dialect.LARRY_PHASE_UNKNOWN, health=0, last_command_id=last_answered, obstacle_m=obstacle_m)
        return larry_status(
            t_ns,
            phase=PHASES[Phase(mission.phase)],
            health=health_to_mavlink(mission.health),
            last_command_id=last_answered,
            obstacle_m=obstacle_m,
            progress=mission.progress,
        )
