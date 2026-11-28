"""Scripted fake operator: sends commands at given times, retries until acked.

`script` is `"<seconds after start> <command> [args]; ..."`, for example
`"1.0 start_up; 2.0 leave_base; 3.0 task 10 5"`. For an interactive operator
use the CLI instead (`python -m fakes.operator_cli`, same logic: fakes.operator).
"""

from dataclasses import dataclass, field
from typing import Annotated, final, override

from larry.clock import NS_PER_S, Time
from larry.messages import MavlinkFrame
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
