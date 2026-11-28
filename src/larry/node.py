"""The node contract: a step function with declared ports.

    (state', outputs) = node.step(state, inputs, t)

`inputs`/`outputs` are dataclasses whose fields declare ports (larry.ports).
A node never touches a transport, a clock, or a service name.
"""

from typing import Protocol

from larry.clock import Time


class Node[S, I, O](Protocol):
    """Implementations should be immutable: all mutable state goes in S and is
    passed through `step`. Parameters (thresholds, seeds) are fields."""

    @property
    def name(self) -> str: ...
    @property
    def inputs(self) -> type[I]: ...
    @property
    def outputs(self) -> type[O]: ...

    def init(self) -> S: ...
    def step(self, state: S, inputs: I, t: Time) -> tuple[S, O]: ...
