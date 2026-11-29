"""Battery monitor (R-F-05): raise Alarm.BATTERY_LOW once, when the charge drops below `low`.

Triggers: each battery update (a State input). The alarm is an Event: the
mission state machine reacts to it (return to base). Alarms have many
writers (the brake raises OBSTACLE_TOO_CLOSE on the same service).
The flag latches: the battery does not recharge outside the base.
"""

from dataclasses import dataclass, field
from typing import Annotated, final, override

from larry.messages import Alarm, Battery
from larry.core.node import AbstractNode
from larry.core.ports import EventOut, Latest, StateIn
from larry.core.registry import register
from larry.core.triggers import Activation, OnWrite, Triggers


@final
@dataclass(frozen=True, slots=True)
class Inputs:
    battery: Annotated[Latest[Battery], StateIn(Battery)]
    """State of charge, 0 (empty) to 1 (full)."""


@final
@dataclass(frozen=True, slots=True)
class Outputs:
    alarms: Annotated[frozenset[Alarm], EventOut(Alarm)] = frozenset()
    """BATTERY_LOW, in one step only."""


@final
@dataclass(frozen=True, slots=True)
class Params:
    """The params of `BatteryMonitor` (config sets them; frozen: `step` reads them only)."""

    low: float = 0.2
    """Threshold, as a fraction of full charge."""


@register("health.battery_monitor")
@final
@dataclass(slots=True)
class BatteryMonitor(AbstractNode[Params, Inputs, Outputs]):
    """Raises BATTERY_LOW once (R-F-05).

    A NaN charge also raises the alarm (the comparison with `low` fails).
    """

    name: str = "battery_monitor"
    params: Params = field(default_factory=Params)
    raised: bool = field(default=False, init=False)
    """State: the alarm was raised."""

    @override
    def triggers(self) -> Triggers:
        return (OnWrite("battery"),)

    @override
    def step(self, inputs: Inputs, _act: Activation, /) -> Outputs:
        b = inputs.battery.value
        if self.raised or b is None or b.charge >= self.params.low:
            return Outputs()
        self.raised = True
        return Outputs(frozenset({Alarm.BATTERY_LOW}))
