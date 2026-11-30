"""Link model: one direction of a MAVLink link, between two computers (sim only).

On the vehicle a link is UDP; in sim, this node stands in for it. A frame
written to `tx` at t_ns arrives on `rx` at t_ns + latency + jitter, unless it is
lost. Latency, jitter and loss are physical properties of the link (config
values), and the draws are seeded (fakes.noise), so a sim run is
reproducible. Jitter can reorder frames, as UDP can.

Triggers: each frame written (OnWrite tx), and a wake-up at the next delivery (`wake_at_ns`).
"""

from dataclasses import dataclass, field
from typing import Annotated, Final, final, override

from larry.core.clock import ns_from_s
from larry.messages import MavlinkFrame
from larry.core.node import AbstractWakingNode
from larry.core.ports import StreamIn, StreamOut
from larry.core.registry import register
from larry.core.triggers import Activation, OnWrite, Triggers

from fakes.noise import rng

LINK_NOISE: Final = 7  # noise stream id (fakes.noise)
DEPTH: Final = 64
"""Frames `tx` buffers between two steps (the largest StreamIn depth)."""


@final
@dataclass(frozen=True, slots=True)
class Inputs:
    tx: Annotated[tuple[MavlinkFrame, ...], StreamIn(MavlinkFrame, depth=DEPTH)]
    """Frames the sender puts on the link."""


@final
@dataclass(frozen=True, slots=True)
class Outputs:
    rx: Annotated[tuple[MavlinkFrame, ...], StreamOut(MavlinkFrame)] = ()
    """Frames that arrive now, in order of arrival."""


@final
@dataclass(frozen=True, slots=True)
class InFlight:
    """A frame on the link, not yet delivered."""

    arrives_ns: int
    n: int  # order of sending: ties keep it
    frame: MavlinkFrame


@final
@dataclass(frozen=True, slots=True)
class Params:
    """The params of `Link` (config sets them; frozen: `step` reads them only)."""

    latency_s: float = 0.005
    """Fixed delay of every frame (s)."""
    jitter_s: float = 0.0
    """Extra delay, uniform in [0, jitter_s) (s)."""
    loss: float = 0.0  # probability that a frame is lost
    seed: int = 0


@register("fake.link")
@final
@dataclass(slots=True)
class Link(AbstractWakingNode[Params, Inputs, Outputs]):
    """One direction of a link (sim only); see the module docstring.

    Triggers: OnWrite tx (a frame to send), and a wake-up at the next arrival.
    """

    name: str = "link"
    params: Params = field(default_factory=Params)
    flying: list[InFlight] = field(default_factory=list[InFlight], init=False)
    """State: the frames in flight, sorted by arrival."""
    sent: int = field(default=0, init=False)
    """State: the count of frames sent (lost ones too): it seeds each frame's draws."""

    def __check_init__(self) -> None:  # pyright: ignore[reportImplicitOverride]  # adds a check; the base's still runs (larry.core.abstract)
        if not 0.0 <= self.params.loss < 1.0 or self.params.latency_s <= 0.0 or self.params.jitter_s < 0.0:
            raise ValueError(f"{self.name}: need 0 <= loss < 1, latency_s > 0, jitter_s >= 0")

    @override
    def triggers(self) -> Triggers:
        return (OnWrite("tx"),)

    @override
    def step(self, inputs: Inputs, act: Activation, /) -> Outputs:
        for frame in inputs.tx:
            # One generator per frame: the draws depend on (t_ns, frame count) only, so a run replays exactly.
            r = rng(self.params.seed, LINK_NOISE, act.t_ns, self.sent)
            lost = r.random() < self.params.loss
            delay_ns = ns_from_s(self.params.latency_s + self.params.jitter_s * r.random())
            if not lost:
                self.flying.append(InFlight(act.t_ns + delay_ns, self.sent, frame))
            self.sent += 1
        self.flying.sort(key=lambda f: (f.arrives_ns, f.n))
        arrived = tuple(f.frame for f in self.flying if f.arrives_ns <= act.t_ns)
        self.flying = [f for f in self.flying if f.arrives_ns > act.t_ns]
        return Outputs(arrived)

    @override
    def wake_at_ns(self) -> int | None:
        """The next arrival (all in flight are after the last step: `step` delivered the rest). None: nothing in flight."""
        return self.flying[0].arrives_ns if self.flying else None
