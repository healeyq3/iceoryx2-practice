"""Scripted fake operators: send commands at given times.

`script` is `"<seconds after start> <command> [args]; ..."`, for example
`"1.0 start_up; 2.0 leave_base; 3.0 task 10 5"`.

- `fake.operator`: over the MAVLink operator link (configs/sim_mavlink.toml);
  retries until acked. For an interactive operator use the CLI instead
  (`python -m fakes.operator_cli`, same logic: fakes.operator).
- `fake.operator.bus`: straight onto the MU bus (`commands`), with no bridge and
  no loss (configs/sim.toml). It resends a command after `retry_s` while the
  state machine answers TEMPORARILY_REJECTED, as the MAVLink operator does.
"""

from dataclasses import dataclass, field
from typing import Annotated, final, override

from larry.clock import NS_PER_S, Time
from larry.messages import CommandResult, CommandVerdict, Header, MavlinkFrame, OperatorCommand
from larry.node import AbstractNode
from larry.nodes.cu_bridge import LINK_DEPTH
from larry.ports import StreamIn, StreamOut
from larry.registry import register

from fakes.operator import OperatorState, parse_script, step


@dataclass(frozen=True)
class Inputs:
    downlink: Annotated[tuple[MavlinkFrame, ...], StreamIn(MavlinkFrame, depth=LINK_DEPTH)]


@dataclass(frozen=True)
class Outputs:
    uplink: Annotated[tuple[MavlinkFrame, ...], StreamOut(MavlinkFrame)] = ()


@dataclass(frozen=True)
class ScriptState:
    link: OperatorState = field(default_factory=OperatorState)
    start: Time | None = None
    next_order: int = 0  # index into the script


@register("fake.operator")
@final
@dataclass(frozen=True, slots=True)
class FakeOperator(AbstractNode[ScriptState, Inputs, Outputs]):
    script: str = ""
    retry_s: float = 1.0  # a slow, lossy link: retry rarely
    heartbeat_s: float = 1.0
    name: str = "operator"

    def __check_init__(self) -> None:
        parse_script(self.script)  # a bad script fails at config load

    @override
    def init(self) -> ScriptState:
        return ScriptState()

    @override
    def step(self, state: ScriptState, inputs: Inputs, t: Time, /) -> tuple[ScriptState, Outputs]:
        start = t if state.start is None else state.start
        script = parse_script(self.script)
        due = [order for at, order in script[state.next_order :] if start + round(at * NS_PER_S) <= t]
        link, frames, _events = step(state.link, inputs.downlink, due, t, retry_s=self.retry_s, heartbeat_s=self.heartbeat_s)
        return ScriptState(link, start, state.next_order + len(due)), Outputs(uplink=frames)


def restamp(c: OperatorCommand, t: Time) -> OperatorCommand:
    return OperatorCommand(header=Header(stamp_ns=t), command_id=c.command_id, kind=c.kind, target=c.target)


@dataclass(frozen=True)
class BusInputs:
    verdicts: Annotated[tuple[CommandVerdict, ...], StreamIn(CommandVerdict)]


@dataclass(frozen=True)
class BusOutputs:
    commands: Annotated[tuple[OperatorCommand, ...], StreamOut(OperatorCommand)] = ()


@dataclass(frozen=True)
class BusState:
    start: Time | None = None
    next_order: int = 0  # index into the script
    sent: tuple[OperatorCommand, ...] = ()  # every command sent, by ID - 1
    retries: tuple[tuple[Time, int], ...] = ()  # (due, command ID): temporarily rejected


@register("fake.operator.bus")
@final
@dataclass(frozen=True, slots=True)
class FakeBusOperator(AbstractNode[BusState, BusInputs, BusOutputs]):
    script: str = ""
    retry_s: float = 1.0
    name: str = "operator"

    def __check_init__(self) -> None:
        parse_script(self.script)

    @override
    def init(self) -> BusState:
        return BusState()

    @override
    def step(self, state: BusState, inputs: BusInputs, t: Time, /) -> tuple[BusState, BusOutputs]:
        start = t if state.start is None else state.start
        script = parse_script(self.script)
        due = [order for at, order in script[state.next_order :] if start + round(at * NS_PER_S) <= t]
        retry = round(self.retry_s * NS_PER_S)
        later = [(t + retry, v.command_id) for v in inputs.verdicts if v.result == CommandResult.TEMPORARILY_REJECTED]
        retries = (*state.retries, *later)
        resend = [restamp(state.sent[cid - 1], t) for at, cid in retries if at <= t]
        new = [
            OperatorCommand(header=Header(stamp_ns=t), command_id=len(state.sent) + 1 + i, kind=o.kind, target=o.target)
            for i, o in enumerate(due)
        ]
        new_state = BusState(start, state.next_order + len(due), (*state.sent, *new), tuple(r for r in retries if r[0] > t))
        return new_state, BusOutputs(commands=(*resend, *new))
