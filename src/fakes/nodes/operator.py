"""Scripted fake operator, over the MAVLink operator link (about-larry.md R-I-02).

`script` is `"<seconds after start> <command> [args]; ..."`, for example
`"1.0 start_up; 2.0 leave_base; 2.5 task 40 0"`. Commands are retried every
`retry_s` until acknowledged (TEMPORARILY_REJECTED is not an end). The
logic is fakes.operator.step.

Triggers: frames from the mission unit (OnWrite downlink), a heartbeat
period, and a wake-up at the next script entry or retry (`wake_at_ns`).
"""

from dataclasses import dataclass, field
from typing import Annotated, final, override

from larry.core.clock import ns_from_s
from larry.messages import MavlinkFrame
from larry.core.node import AbstractWakingNode
from larry.mavlink.codec import LINK_DEPTH
from larry.core.ports import StreamIn, StreamOut
from larry.core.registry import register
from larry.core.triggers import Activation, Every, OnWrite, Triggers

from fakes.operator import OperatorState, parse_script, step


@final
@dataclass(frozen=True, slots=True)
class Inputs:
    downlink: Annotated[tuple[MavlinkFrame, ...], StreamIn(MavlinkFrame, depth=LINK_DEPTH)]
    """Frames from the mission unit: acks and telemetry."""


@final
@dataclass(frozen=True, slots=True)
class Outputs:
    uplink: Annotated[tuple[MavlinkFrame, ...], StreamOut(MavlinkFrame)] = ()
    """Frames to the mission unit: commands, retries, heartbeats."""


@final
@dataclass(frozen=True, slots=True)
class Params:
    """The params of `FakeOperator` (config sets them; frozen: `step` reads them only)."""

    script: str = ""
    """`"<seconds after start> <command> [args]; ..."` (fakes.operator.parse_script)."""
    retry_s: float = 1.0  # a slow, lossy link: retry rarely
    heartbeat_s: float = 1.0


@register("fake.operator")
@final
@dataclass(slots=True)
class FakeOperator(AbstractWakingNode[Params, Inputs, Outputs]):
    """A scripted operator (computer 3, sim only); see the module docstring."""

    name: str = "operator"
    params: Params = field(default_factory=Params)

    # --- state ---
    link: OperatorState = field(default_factory=OperatorState, init=False)
    """The operator's end of the link (fakes.operator)."""
    start_ns: int = field(default=0, init=False)
    """t0; script times are relative to it."""
    next_order: int = field(default=0, init=False)
    """Index into the script of the next order to send."""
    next_wake_ns: int | None = field(default=None, init=False)
    """The next script entry or retry after the last step, whichever is first. None: neither."""

    def __check_init__(self) -> None:  # pyright: ignore[reportImplicitOverride]  # adds a check; the base's still runs (larry.core.abstract)
        _ = parse_script(self.params.script)  # a bad script fails at config load

    @override
    def triggers(self) -> Triggers:
        return (OnWrite("downlink"), Every(ns_from_s(self.params.heartbeat_s), "heartbeat"))

    @override
    def step(self, inputs: Inputs, act: Activation, /) -> Outputs:
        t_ns = act.t_ns
        if act.started:
            self.start_ns = t_ns
        script = parse_script(self.params.script)
        due = [order for at, order in script[self.next_order :] if self.start_ns + ns_from_s(at) <= t_ns]
        self.link, frames, _events = step(self.link, inputs.downlink, due, t_ns, retry_s=self.params.retry_s, beat=act.ticked("heartbeat"))
        self.next_order += len(due)
        wakes_ns = [p.due_ns for p in self.link.outbox.pending if p.due_ns > t_ns]
        if self.next_order < len(script):
            wakes_ns.append(self.start_ns + ns_from_s(script[self.next_order][0]))
        # Only times after t_ns: a time at or before it would be due again at once.
        self.next_wake_ns = min((w for w in wakes_ns if w > t_ns), default=None)
        return Outputs(frames)

    @override
    def wake_at_ns(self) -> int | None:
        return self.next_wake_ns
