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

How to trace one step (`MissionStateMachine.step`):
- `Seen.of`: what the step knows about the vehicle (position, speed).
- latch the alarms into `MissionState.battery_low` and `MissionState.braked`.
- `judge`: each command, in order of arrival; each can change the state.
- `MissionStateMachine.advance`: at most one event transition.
- `MissionStateMachine.report` and `MANEUVER`: what to publish; written only
  if it differs from what the previous step published.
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
"""The phases in which the mission unit's guidance drives Larry (the CU follows it)."""
OUT_OF_BASE: Final = frozenset({Phase.LEAVE_BASE, Phase.DRIVE_TO_TASK, Phase.PARK_AND_UNLOAD})
"""The phases from which ABORT, RETURN_TO_BASE and a low battery send Larry back to base."""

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
    """Does the mission unit have guidance authority in this phase?

    `phase` is the raw `Mission.phase` value. An unknown value raises ValueError.
    """
    return Phase(phase) in MU_AUTHORITY


@final
@dataclass(frozen=True, slots=True)
class Inputs:
    commands: Annotated[tuple[Incoming[OperatorCommand], ...], RequestIn(OperatorCommand, CommandVerdict)]
    """Operator commands from the operator bridge. Each gets one verdict in this step."""
    vehicle_state: Annotated[Latest[VehicleState], StateIn(VehicleState)]
    """The control unit's estimate (local frame), via the CU bridge. Used for arrival and progress."""
    cu_status: Annotated[Latest[ControlUnitStatus], StateIn(ControlUnitStatus)]
    """The CU's echo of the maneuver it executes, and `done` for LEAVE_BASE and PARK."""
    cu_link: Annotated[Latest[LinkStatus], StateIn(LinkStatus)]
    """Control-unit link up or down (from the CU bridge). Health flag only."""
    operator_link: Annotated[Latest[LinkStatus], StateIn(LinkStatus)]
    """Operator link up or down (from the operator bridge). Health flag only."""
    alarms: Annotated[frozenset[Alarm], EventIn(Alarm)]
    """OBSTACLE_TOO_CLOSE (emergency brake) and BATTERY_LOW (battery monitor). Latched in the state."""


@final
@dataclass(frozen=True, slots=True)
class Outputs:
    mission: Annotated[Mission | None, StateOut(Mission)] = None
    """Phase, goal, health and progress. None: unchanged since the last write."""
    maneuver: Annotated[ManeuverRequest | None, StateOut(ManeuverRequest)] = None
    """The CU maneuver for the phase (the authority handover). None: unchanged."""
    verdicts: Annotated[tuple[Reply[CommandVerdict], ...], ReplyOut(CommandVerdict)] = ()
    """One reply per received command, in order of arrival."""


@final
@dataclass(frozen=True, slots=True)
class Report:
    """What `Mission` says, without its stamp. The node writes `Mission` only when this changes.

    The step compares a new Report with the previous one. The stamp is left out,
    so that the same content at a later t does not count as a change.
    """

    phase: Phase
    goal: Vec | None
    """The current target in the local frame (m): the task or the base. None: no goal in this phase."""
    health: int
    """HealthFlag bits."""
    progress: float | None
    """Task progress in [0, 1]. None: no task progress (NaN in the message)."""

    def message(self, header: Header) -> Mission:
        """The `Mission` message for this report. A None goal becomes `has_goal=False`, goal (0, 0)."""
        progress = math.nan if self.progress is None else self.progress
        return Mission(header, self.phase, self.goal is not None, self.goal or (0.0, 0.0), self.health, progress)


@final
@dataclass(frozen=True, slots=True)
class MissionState:
    """The state the mission carries from one step to the next."""

    phase: Phase = Phase.IDLE_AT_BASE
    task: Vec | None = None
    """The task location in the local frame (m). None: no task (never given, aborted, or done)."""
    leg_start: Vec | None = None
    """Where the drive to the task began (m, local frame), for progress. None: unknown."""
    battery_low: bool = False
    """Latched: the battery does not recharge outside the base."""
    braked: bool = False
    """Latched: clearing needs the operator (not modelled yet: roadmap step 16)."""
    reported: Report | None = None
    """The last Report written as `Mission`. None: nothing written yet."""
    requested: Maneuver | None = None
    """The last maneuver written as `ManeuverRequest`. None: nothing written yet."""


@final
@dataclass(frozen=True, slots=True)
class Seen:
    """What this step knows about the vehicle: the two numbers the decisions use.

    The `vehicle_state` input is a `Latest[VehicleState]`; its value is None
    until the CU bridge writes the first vehicle state. `Seen` reduces it to
    what `judge`, `advance` and `progress` need, and gives that case fixed
    values. So these functions never handle a missing message.
    `Seen.of` builds it.

    The value can be stale (control-unit link lost): `Seen` does not check its age.
    """

    position: Vec | None
    """The latest position in the local frame (m). None: no vehicle state yet, so no arrival and no progress."""
    speed: float
    """The latest speed, |velocity| (m/s). 0.0 when no vehicle state has arrived yet.

    The 0.0 cannot cause an arrival: arrival also needs a position.
    """

    @staticmethod
    def of(vehicle: VehicleState | None) -> "Seen":
        """From the latest vehicle state; `Seen(None, 0.0)` if there is none yet."""
        if vehicle is None:
            return Seen(None, 0.0)
        return Seen(vec(vehicle.position), norm(vec(vehicle.velocity)))


def judge(m: MissionState, cmd: OperatorCommand, seen: Seen) -> tuple[MissionState, CommandResult]:
    """Judge one operator command in the current phase, and apply it if it is valid.

    Returns the new state and the verdict. ACCEPTED: applied. DENIED: not valid
    in this phase; the state is unchanged. TEMPORARILY_REJECTED: LEAVE_BASE
    before START_UP; the operator retries (docs/mission.md §3).
    `seen` gives the start of a new leg when TASK re-targets a drive.
    """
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
    """The mission node (R-F-06, R-F-08): the phase, the guidance authority, and command verdicts.

    Triggers: OnWrite on every input; see the module docstring for the order of one step.
    Reads operator commands, vehicle state, CU status, link status and alarms.
    Writes `Mission` and `ManeuverRequest` on change, and one verdict per command.
    """

    base_x_m: float = 0.0
    """Base location, x (m, local frame)."""
    base_y_m: float = 0.0
    """Base location, y (m, local frame)."""
    arrive_radius_m: float = 0.5
    arrive_speed_mps: float = 0.2
    name: str = "mission"

    @property
    def base(self) -> Vec:
        """The base location (m, local frame)."""
        return (self.base_x_m, self.base_y_m)

    @override
    def init(self) -> MissionState:
        return MissionState()

    @override
    def triggers(self) -> Triggers:
        return tuple(OnWrite(p) for p in ("commands", "vehicle_state", "cu_status", "cu_link", "operator_link", "alarms"))

    @override
    def step(self, state: MissionState, inputs: Inputs, act: Activation, /) -> tuple[MissionState, Outputs]:
        seen = Seen.of(inputs.vehicle_state.value)
        # Latch the alarms first, so that `judge` already denies START_UP and
        # LEAVE_BASE in the step that receives BATTERY_LOW.
        m = replace(
            state,
            battery_low=state.battery_low or Alarm.BATTERY_LOW in inputs.alarms,
            braked=state.braked or Alarm.OBSTACLE_TOO_CLOSE in inputs.alarms,
        )
        # Commands first, in order of arrival: each verdict sees the effect of the previous ones.
        verdicts: list[Reply[CommandVerdict]] = []
        for r in inputs.commands:
            m, result = judge(m, r.request, seen)
            verdicts.append(Reply(r.id, CommandVerdict(Header(act.t), r.request.command_id, result)))
        # Then at most one event transition.
        m = self.advance(m, seen, inputs.cu_status.value)

        # Publish only what changed since the previous step.
        report = self.report(m, seen, inputs)
        maneuver = MANEUVER[m.phase]
        out = Outputs(
            mission=report.message(Header(act.t)) if report != state.reported else None,
            maneuver=ManeuverRequest(Header(act.t), maneuver) if maneuver is not state.requested else None,
            verdicts=tuple(verdicts),
        )
        return replace(m, reported=report, requested=maneuver), out

    def advance(self, m: MissionState, seen: Seen, cu: ControlUnitStatus | None) -> MissionState:
        """Transitions on events, not commands. At most one per step.

        The checks run in priority order (docs/mission.md §2, "Events"); the
        first that applies wins. `cu` is the latest CU status (None: none yet).
        """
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
        """Within `arrive_radius_m` of `goal` and slower than `arrive_speed_mps`. False with no position."""
        near = seen.position is not None and distance(seen.position, goal) < self.arrive_radius_m
        return near and seen.speed < self.arrive_speed_mps

    def goal(self, m: MissionState) -> Vec | None:
        """The target of the current leg: the task in DRIVE_TO_TASK, the base in RETURN_TO_BASE, else None."""
        if m.phase is Phase.DRIVE_TO_TASK:
            return m.task
        if m.phase is Phase.RETURN_TO_BASE:
            return self.base
        return None

    def report(self, m: MissionState, seen: Seen, inputs: Inputs) -> Report:
        """What `Mission` should say after this step: phase, goal, health bits and progress.

        Progress never goes backwards within a leg (same phase and goal as the
        last report), because the position estimate is noisy.
        """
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
        """Task progress in [0, 1], in steps of 1 % (so Mission changes at most 100 times per leg).

        None outside DRIVE_TO_TASK, or when the task, the leg start or the position is unknown.
        1.0 when the leg has zero length.
        """
        if m.phase is not Phase.DRIVE_TO_TASK or m.task is None or m.leg_start is None or seen.position is None:
            return None
        total = distance(m.leg_start, m.task)
        if total == 0.0:
            return 1.0
        return round(min(1.0, max(0.0, 1.0 - distance(seen.position, m.task) / total)), 2)


def _lost(link: Latest[LinkStatus]) -> bool:
    """True if the link was reported and is down. Never reported counts as not lost."""
    return link.value is not None and not link.value.connected
