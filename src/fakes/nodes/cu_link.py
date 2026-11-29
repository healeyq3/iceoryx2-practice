"""The fake control unit's MAVLink side: frames from the MU <-> the fake CU's ports.

- SET_POSITION_TARGET_LOCAL_NED -> `guidance` for the fake control unit.
- COMMAND_LONG LARRY_CMD_EMERGENCY_BRAKE -> `brake` (once per command ID), and
  COMMAND_ACK for every copy.
- COMMAND_LONG LARRY_CMD_MANEUVER -> the maneuver to execute, acked. A maneuver
  is a "set state" command, so the newest wins: one with an ID lower than the
  last applied one is acked but ignored (it was overtaken on the link). The
  maneuver goes to the fake CU every tick (`maneuver`, latest value).
- `state` (the fake CU's estimate) -> LOCAL_POSITION_NED, and `status` ->
  LARRY_CU_STATUS, every tick.
- HEARTBEAT out every `heartbeat_s`.

Controlled stop (about-larry.md §5, "MU dead or MU heartbeat lost"): if no MU
heartbeat arrives for `heartbeat_timeout_s`, ignore MU guidance and command
zero velocity, and HOLD. The fake CU then decelerates at its normal limit (a controlled
stop, gentler than the emergency brake). The stop latches; in the real system
the operator clears the fault (about-larry §2), which the fakes do not model
yet. Before the first MU heartbeat the CU holds still ("not connected yet").
"""

from dataclasses import dataclass, field
from typing import Annotated, final, override

from larry.clock import Time
from larry.mavlink import dialect
from larry.mavlink.codec import CONTROL_UNIT, MavMessage, pack, unpack
from larry.mavlink.reliable import Inbox, Liveness, every, seconds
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
from larry.messages import BrakeCommand, ControlUnitStatus, Guidance, Header, Maneuver, ManeuverRequest, MavlinkFrame, State
from larry.node import AbstractNode
from larry.nodes.cu_bridge import LINK_DEPTH
from larry.ports import StreamIn, StreamOut
from larry.registry import register


@dataclass(frozen=True)
class Inputs:
    uplink: Annotated[tuple[MavlinkFrame, ...], StreamIn(MavlinkFrame, depth=LINK_DEPTH)]
    state: Annotated[tuple[State, ...], StreamIn(State)]
    status: Annotated[tuple[ControlUnitStatus, ...], StreamIn(ControlUnitStatus)]


@dataclass(frozen=True)
class Outputs:
    downlink: Annotated[tuple[MavlinkFrame, ...], StreamOut(MavlinkFrame)] = ()
    guidance: Annotated[tuple[Guidance, ...], StreamOut(Guidance)] = ()
    brake: Annotated[tuple[BrakeCommand, ...], StreamOut(BrakeCommand)] = ()
    maneuver: Annotated[tuple[ManeuverRequest, ...], StreamOut(ManeuverRequest)] = ()


@dataclass(frozen=True)
class LinkState:
    seq: int = 0
    inbox: Inbox = field(default_factory=Inbox)
    mu: Liveness = field(default_factory=Liveness)
    controlled_stop: bool = False
    last_heartbeat: Time | None = None
    maneuver: Maneuver = Maneuver.HOLD  # the newest maneuver the MU requested
    maneuver_id: int = 0  # its command ID


@register("fake.control_unit.link")
@final
@dataclass(frozen=True, slots=True)
class ControlUnitLink(AbstractNode[LinkState, Inputs, Outputs]):
    heartbeat_s: float = 1.0
    heartbeat_timeout_s: float = 3.0
    name: str = "cu_link"

    @override
    def init(self) -> LinkState:
        return LinkState()

    @override
    def step(self, state: LinkState, inputs: Inputs, t: Time, /) -> tuple[LinkState, Outputs]:
        inbox, mu = state.inbox, state.mu
        maneuver, maneuver_id = state.maneuver, state.maneuver_id
        send: list[MavMessage] = []
        guidance: list[Guidance] = []
        brake: list[BrakeCommand] = []
        for m in unpack(inputs.uplink):
            if isinstance(m, Heartbeat):
                mu = mu.heard(t)
            elif isinstance(m, PositionTarget):
                if (g := guidance_from_mavlink(m, t)) is not None:
                    guidance.append(g)
            elif isinstance(m, CommandLong):
                b, r = brake_from_mavlink(m, t), maneuver_from_mavlink(m, t)
                if b is None and r is None:
                    send.append(ack(m, dialect.MAV_RESULT_UNSUPPORTED))
                    continue
                inbox, new = inbox.receive(command_id(m))
                if new and b is not None:
                    brake.append(b)
                if new and r is not None and command_id(m) > maneuver_id:  # newest wins
                    maneuver, maneuver_id = Maneuver(r.maneuver), command_id(m)
                send.append(ack(m, dialect.MAV_RESULT_ACCEPTED))

        stop = state.controlled_stop or mu.lost(t, seconds(self.heartbeat_timeout_s))
        hold = stop or mu.last_heard is None
        if hold:
            guidance = [Guidance(header=Header(stamp_ns=t), velocity=(0.0, 0.0))]
        request = ManeuverRequest(header=Header(stamp_ns=t), maneuver=Maneuver.HOLD if hold else maneuver)

        send += [state_to_mavlink(s) for s in inputs.state[-1:]]
        send += [cu_status_to_mavlink(s) for s in inputs.status[-1:]]
        last_heartbeat = state.last_heartbeat
        if every(last_heartbeat, t, seconds(self.heartbeat_s)):
            send.append(heartbeat(dialect.MAV_TYPE_GROUND_ROVER))
            last_heartbeat = t

        seq, frames = pack(send, CONTROL_UNIT, state.seq, t)
        new_state = LinkState(seq, inbox, mu, stop, last_heartbeat, maneuver, maneuver_id)
        out = Outputs(downlink=frames, guidance=tuple(guidance[-1:]), brake=tuple(brake), maneuver=(request,))
        return new_state, out
