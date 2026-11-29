"""Mission state machine: phases and guidance authority (about-larry.md §2, docs/mission.md).

Triggers: any input written. No period: the mission changes only when
something happens (a command, a new vehicle state, a status, an alarm).

Each step, in this order:
1. Answer every operator command in the step that receives it (a Request
   server): ACCEPTED, DENIED, or TEMPORARILY_REJECTED (valid later; the
   operator retries).
2. Advance on events: brake alarm -> controlled stop; battery alarm -> return
   to base; the control unit reports LEAVE_BASE done -> drive to task;
   arrival at the task -> park; arrival at base -> idle. "Arrival": within
   `arrive_radius_m` and slower than `arrive_speed_mps`, so the handover to
   the control unit happens near standstill.
3. Write `Mission` and `ManeuverRequest` (State outputs) only when they change.
   The maneuver request is the authority handover; the control unit's status
   echo is its acknowledgement. A reader that starts late sees both at once.

The mission unit has guidance authority in DRIVE_TO_TASK and RETURN_TO_BASE only.
"""

import math
from dataclasses import dataclass, replace
from typing import Annotated, Final, final, override

from larry.nodes.guidance.geometry import Vec, distance, norm, vec
from larry.messages import (
    Alarm,
    CommandResult,
    CommandVerdict,
    ControlUnitStatus,
    Header,
    HealthFlag,
    LinkStatus,
    Maneuver,
    ManeuverRequest,
    Mission,
    OperatorCommand,
    OperatorCommandKind,
    Phase,
    VehicleState,
)
from larry.core.node import AbstractNode
from larry.core.ports import EventIn, Incoming, Latest, Reply, ReplyOut, RequestIn, StateIn, StateOut
from larry.core.registry import register
from larry.core.triggers import Activation, OnWrite, Triggers

MU_AUTHORITY: Final = frozenset({Phase.DRIVE_TO_TASK, Phase.RETURN_TO_BASE})
OUT_OF_BASE: Final = frozenset({Phase.LEAVE_BASE, Phase.DRIVE_TO_TASK, Phase.PARK_AND_UNLOAD})

# The control unit's maneuver in each phase: the authority handover.
MANEUVER: Final[dict[Phase, Maneuver]] = {
    Phase.IDLE_AT_BASE: Maneuver.HOLD,
    Phase.READY: Maneuver.HOLD,
    Phase.LEAVE_BASE: Maneuver.LEAVE_BASE,
    Phase.DRIVE_TO_TASK: Maneuver.FOLLOW_GUIDANCE,
    Phase.PARK_AND_UNLOAD: Maneuver.PARK,
    Phase.RETURN_TO_BASE: Maneuver.FOLLOW_GUIDANCE,
    Phase.CONTROLLED_STOP: Maneuver.HOLD,
}


def has_authority(phase: int) -> bool:
    """Does the mission unit have guidance authority in this phase?"""
    return Phase(phase) in MU_AUTHORITY


@final
@dataclass(frozen=True, slots=True)
class Inputs:
    commands: Annotated[tuple[Incoming[OperatorCommand], ...], RequestIn(OperatorCommand, CommandVerdict)]
    vehicle_state: Annotated[Latest[VehicleState], StateIn(VehicleState)]
    cu_status: Annotated[Latest[ControlUnitStatus], StateIn(ControlUnitStatus)]
    cu_link: Annotated[Latest[LinkStatus], StateIn(LinkStatus)]
    operator_link: Annotated[Latest[LinkStatus], StateIn(LinkStatus)]
    alarms: Annotated[frozenset[Alarm], EventIn(Alarm)]


@final
@dataclass(frozen=True, slots=True)
class Outputs:
    mission: Annotated[Mission | None, StateOut(Mission)] = None
    maneuver: Annotated[ManeuverRequest | None, StateOut(ManeuverRequest)] = None
    verdicts: Annotated[tuple[Reply[CommandVerdict], ...], ReplyOut(CommandVerdict)] = ()


@final
@dataclass(frozen=True, slots=True)
class Report:
    """What Mission says, without its stamp: written only when this changes."""

    phase: Phase
    goal: Vec | None
    health: int
    progress: float | None  # None: no task progress (NaN in the message)

    def message(self, header: Header) -> Mission:
        progress = math.nan if self.progress is None else self.progress
        return Mission(header, self.phase, self.goal is not None, self.goal or (0.0, 0.0), self.health, progress)


@final
@dataclass(frozen=True, slots=True)
class MissionState:
    phase: Phase = Phase.IDLE_AT_BASE
    task: Vec | None = None
    leg_start: Vec | None = None  # where the drive to the task began (for progress)
    battery_low: bool = False  # latched: the battery does not recharge outside the base
    braked: bool = False  # latched: clearing needs the operator (not modelled yet: roadmap step 16)
    reported: Report | None = None
    requested: Maneuver | None = None


@final
@dataclass(frozen=True, slots=True)
class Seen:
    """What this step knows about the vehicle."""

    position: Vec | None
    speed: float


def judge(m: MissionState, cmd: OperatorCommand, seen: Seen) -> tuple[MissionState, CommandResult]:
    """One operator command, on its own merits in the current phase."""
    phase, kind = m.phase, OperatorCommandKind(cmd.kind)
    new: MissionState | None = None
    match kind:
        case OperatorCommandKind.START_UP if phase is Phase.IDLE_AT_BASE and not m.battery_low:
            new = replace(m, phase=Phase.READY)
        case OperatorCommandKind.LEAVE_BASE if phase is Phase.IDLE_AT_BASE and not m.battery_low:
            return m, CommandResult.TEMPORARILY_REJECTED  # START_UP may still be on its way
        case OperatorCommandKind.LEAVE_BASE if phase is Phase.READY and not m.battery_low:
            new = replace(m, phase=Phase.LEAVE_BASE)
        case OperatorCommandKind.TASK if phase in (Phase.IDLE_AT_BASE, Phase.READY, Phase.LEAVE_BASE):
            new = replace(m, task=vec(cmd.target))
        case OperatorCommandKind.TASK if phase is Phase.DRIVE_TO_TASK:
            new = replace(m, task=vec(cmd.target), leg_start=seen.position)
        case OperatorCommandKind.ABORT if phase in (Phase.IDLE_AT_BASE, Phase.READY):
            new = replace(m, phase=Phase.IDLE_AT_BASE, task=None)
        case OperatorCommandKind.ABORT if phase in OUT_OF_BASE:
            new = replace(m, phase=Phase.RETURN_TO_BASE, task=None)
        case OperatorCommandKind.RETURN_TO_BASE if phase in OUT_OF_BASE:
            new = replace(m, phase=Phase.RETURN_TO_BASE)
        case OperatorCommandKind.UNLOAD_DONE if phase is Phase.PARK_AND_UNLOAD:
            new = replace(m, phase=Phase.RETURN_TO_BASE, task=None)
        case _:  # incl. CLEAR_FAULT: clearing a stop is not modelled yet (roadmap step 16)
            pass
    return (m, CommandResult.DENIED) if new is None else (new, CommandResult.ACCEPTED)


@register("mission.state_machine")
@final
@dataclass(frozen=True, slots=True)
class MissionStateMachine(AbstractNode[MissionState, Inputs, Outputs]):
    base_x_m: float = 0.0
    base_y_m: float = 0.0
    arrive_radius_m: float = 0.5
    arrive_speed_mps: float = 0.2
    name: str = "mission"

    @property
    def base(self) -> Vec:
        return (self.base_x_m, self.base_y_m)

    @override
    def init(self) -> MissionState:
        return MissionState()

    @override
    def triggers(self) -> Triggers:
        return tuple(OnWrite(p) for p in ("commands", "vehicle_state", "cu_status", "cu_link", "operator_link", "alarms"))

    @override
    def step(self, state: MissionState, inputs: Inputs, act: Activation, /) -> tuple[MissionState, Outputs]:
        v = inputs.vehicle_state.value
        seen = Seen(vec(v.position), norm(vec(v.velocity))) if v is not None else Seen(None, 0.0)
        m = replace(
            state,
            battery_low=state.battery_low or Alarm.BATTERY_LOW in inputs.alarms,
            braked=state.braked or Alarm.OBSTACLE_TOO_CLOSE in inputs.alarms,
        )
        verdicts: list[Reply[CommandVerdict]] = []
        for r in inputs.commands:
            m, result = judge(m, r.request, seen)
            verdicts.append(Reply(r.id, CommandVerdict(Header(act.t), r.request.command_id, result)))
        m = self.advance(m, seen, inputs.cu_status.value)

        report = self.report(m, seen, inputs)
        maneuver = MANEUVER[m.phase]
        out = Outputs(
            mission=report.message(Header(act.t)) if report != state.reported else None,
            maneuver=ManeuverRequest(Header(act.t), maneuver) if maneuver is not state.requested else None,
            verdicts=tuple(verdicts),
        )
        return replace(m, reported=report, requested=maneuver), out

    def advance(self, m: MissionState, seen: Seen, cu: ControlUnitStatus | None) -> MissionState:
        """Transitions on events, not commands. At most one per step."""
        if m.braked and m.phase is not Phase.CONTROLLED_STOP:
            return replace(m, phase=Phase.CONTROLLED_STOP)
        if m.battery_low and m.phase in OUT_OF_BASE:
            return replace(m, phase=Phase.RETURN_TO_BASE)
        if m.phase is Phase.LEAVE_BASE and cu is not None and cu.maneuver == Maneuver.LEAVE_BASE and cu.done:
            return replace(m, phase=Phase.DRIVE_TO_TASK, leg_start=seen.position)
        if m.phase is Phase.DRIVE_TO_TASK and m.task is not None and self.arrived(seen, m.task):
            return replace(m, phase=Phase.PARK_AND_UNLOAD)
        if m.phase is Phase.RETURN_TO_BASE and self.arrived(seen, self.base):
            return replace(m, phase=Phase.IDLE_AT_BASE, task=None)
        return m

    def arrived(self, seen: Seen, goal: Vec) -> bool:
        near = seen.position is not None and distance(seen.position, goal) < self.arrive_radius_m
        return near and seen.speed < self.arrive_speed_mps

    def goal(self, m: MissionState) -> Vec | None:
        if m.phase is Phase.DRIVE_TO_TASK:
            return m.task
        if m.phase is Phase.RETURN_TO_BASE:
            return self.base
        return None

    def report(self, m: MissionState, seen: Seen, inputs: Inputs) -> Report:
        goal = self.goal(m)
        flags = [
            (HealthFlag.OBSTACLE_TOO_CLOSE | HealthFlag.BRAKE_ENGAGED, m.braked),
            (HealthFlag.BATTERY_LOW, m.battery_low),
            (HealthFlag.CONTROL_UNIT_LINK_LOST, _lost(inputs.cu_link)),
            (HealthFlag.OPERATOR_LINK_LOST, _lost(inputs.operator_link)),
        ]
        health = sum(int(flag) for flag, on in flags if on)
        progress = self.progress(m, seen)
        same_leg = m.reported is not None and m.reported.phase is m.phase and m.reported.goal == goal
        before = m.reported.progress if m.reported is not None and same_leg else None
        if progress is not None and before is not None:
            progress = max(progress, before)  # never backwards within a leg (the estimate is noisy)
        return Report(m.phase, goal, health, progress)

    def progress(self, m: MissionState, seen: Seen) -> float | None:
        """Task progress in [0, 1], in steps of 1 % (so Mission changes at most 100 times per leg)."""
        if m.phase is not Phase.DRIVE_TO_TASK or m.task is None or m.leg_start is None or seen.position is None:
            return None
        total = distance(m.leg_start, m.task)
        if total == 0.0:
            return 1.0
        return round(min(1.0, max(0.0, 1.0 - distance(seen.position, m.task) / total)), 2)


def _lost(link: Latest[LinkStatus]) -> bool:
    return link.value is not None and not link.value.connected
