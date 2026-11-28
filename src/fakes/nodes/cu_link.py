"""The fake control unit's MAVLink side: frames from the MU <-> the fake CU's ports.

- SET_POSITION_TARGET_LOCAL_NED -> `guidance` for the fake control unit.
- COMMAND_LONG LARRY_CMD_EMERGENCY_BRAKE -> `brake` (once per command ID), and
  COMMAND_ACK for every copy.
- `state` (the fake CU's estimate) -> LOCAL_POSITION_NED, every tick.
- HEARTBEAT out every `heartbeat_s`.

Controlled stop (about-larry.md §5, "MU dead or MU heartbeat lost"): if no MU
heartbeat arrives for `heartbeat_timeout_s`, ignore MU guidance and command
zero velocity. The fake CU then decelerates at its normal limit (a controlled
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
    guidance_from_mavlink,
    heartbeat,
    state_to_mavlink,
)
from larry.messages import BrakeCommand, Guidance, Header, MavlinkFrame, State
from larry.node import AbstractNode
from larry.nodes.cu_bridge import LINK_DEPTH
from larry.ports import StreamIn, StreamOut
from larry.registry import register


@dataclass(frozen=True)
class Inputs:
    uplink: Annotated[tuple[MavlinkFrame, ...], StreamIn(MavlinkFrame, depth=LINK_DEPTH)]
    state: Annotated[tuple[State, ...], StreamIn(State)]


@dataclass(frozen=True)
class Outputs:
    downlink: Annotated[tuple[MavlinkFrame, ...], StreamOut(MavlinkFrame)] = ()
    guidance: Annotated[tuple[Guidance, ...], StreamOut(Guidance)] = ()
    brake: Annotated[tuple[BrakeCommand, ...], StreamOut(BrakeCommand)] = ()


@dataclass(frozen=True)
class LinkState:
    seq: int = 0
    inbox: Inbox = field(default_factory=Inbox)
    mu: Liveness = field(default_factory=Liveness)
    controlled_stop: bool = False
    last_heartbeat: Time | None = None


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
                b = brake_from_mavlink(m, t)
                if b is None:
                    send.append(ack(m, dialect.MAV_RESULT_UNSUPPORTED))
                    continue
                inbox, new = inbox.receive(command_id(m))
                if new:
                    brake.append(b)
                send.append(ack(m, dialect.MAV_RESULT_ACCEPTED))

        stop = state.controlled_stop or mu.lost(t, seconds(self.heartbeat_timeout_s))
        if stop or mu.last_heard is None:
            guidance = [Guidance(header=Header(stamp_ns=t), velocity=(0.0, 0.0))]

        send += [state_to_mavlink(s) for s in inputs.state[-1:]]
        last_heartbeat = state.last_heartbeat
        if every(last_heartbeat, t, seconds(self.heartbeat_s)):
            send.append(heartbeat(dialect.MAV_TYPE_GROUND_ROVER))
            last_heartbeat = t

        seq, frames = pack(send, CONTROL_UNIT, state.seq, t)
        new_state = LinkState(seq, inbox, mu, stop, last_heartbeat)
        return new_state, Outputs(downlink=frames, guidance=tuple(guidance[-1:]), brake=tuple(brake))
