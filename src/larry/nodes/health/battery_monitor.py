"""Battery monitor (R-F-05): raise Alarm.BATTERY_LOW once, when the charge drops below `low`.

Triggers: each battery update (a State input). The alarm is an Event: the
mission state machine reacts to it (return to base). Alarms have many
writers (the brake raises OBSTACLE_TOO_CLOSE on the same service).
The flag latches: the battery does not recharge outside the base.
"""

from dataclasses import dataclass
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


@final
@dataclass(frozen=True, slots=True)
class Outputs:
    alarms: Annotated[frozenset[Alarm], EventOut(Alarm)] = frozenset()


@register("health.battery_monitor")
@final
@dataclass(frozen=True, slots=True)
class BatteryMonitor(AbstractNode[bool, Inputs, Outputs]):
    low: float = 0.2
    name: str = "battery_monitor"

    @override
    def init(self) -> bool:
        return False

    @override
    def triggers(self) -> Triggers:
        return (OnWrite("battery"),)

    @override
    def step(self, state: bool, inputs: Inputs, _act: Activation, /) -> tuple[bool, Outputs]:
        b = inputs.battery.value
        if state or b is None or b.charge >= self.low:
            return state, Outputs()
        return True, Outputs(frozenset({Alarm.BATTERY_LOW}))
