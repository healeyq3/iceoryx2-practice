"""Mission state machine: phases and guidance authority (about-larry.md §2, docs/mission.md).

Each tick, in this order:
1. Observe: keep the latest vehicle state, control-unit status, battery reading,
   and whether the emergency brake engaged (all in the state: streams deliver
   only new messages).
2. Judge each operator command in arrival order (`judge`): ACCEPTED, DENIED, or
   TEMPORARILY_REJECTED (valid later; the operator retries; E-15). One
   CommandVerdict per command; the operator bridge acks with it (E-14).
3. Advance on events (`advance`): brake -> controlled stop; battery low -> return
   to base; the control unit reports leave base complete -> drive to task;
   arrival at the task -> park; arrival at base -> idle. "Arrival": within
   `arrive_radius_m` and slower than `arrive_speed_mps`, so that the handover
   to the control unit happens when the vehicle is nearly stopped.
4. Publish `Mission` and the `ManeuverRequest` for the phase, every tick
   (latest value). The request is the authority handover; the control unit's
   status echo is its acknowledgement. A `PhaseChange` per phase change.

The MU has guidance authority in DRIVE_TO_TASK and RETURN_TO_BASE only.
"""

import math
from dataclasses import dataclass, replace
from typing import Annotated, final, override

from larry.clock import NS_PER_S, Time
from larry.messages import (
    Battery,
    BrakeCommand,
    CommandResult,
    CommandVerdict,
    ControlUnitStatus,
    Header,
    HealthFlag,
    Maneuver,
    ManeuverRequest,
    Mission,
    OperatorCommand,
    OperatorCommandKind,
    Phase,
    PhaseChange,
    State,
)
from larry.node import AbstractNode
from larry.ports import StreamIn, StreamOut
from larry.registry import register

type Vec = tuple[float, float]

MU_AUTHORITY = frozenset({Phase.DRIVE_TO_TASK, Phase.RETURN_TO_BASE})

# The control unit's maneuver in each phase: the authority handover.
MANEUVER: dict[Phase, Maneuver] = {
    Phase.IDLE_AT_BASE: Maneuver.HOLD,
    Phase.READY: Maneuver.HOLD,
    Phase.LEAVE_BASE: Maneuver.LEAVE_BASE,
    Phase.DRIVE_TO_TASK: Maneuver.FOLLOW_GUIDANCE,
    Phase.PARK_AND_UNLOAD: Maneuver.PARK,
    Phase.RETURN_TO_BASE: Maneuver.FOLLOW_GUIDANCE,
    Phase.CONTROLLED_STOP: Maneuver.HOLD,
}

OUT_OF_BASE = frozenset({Phase.LEAVE_BASE, Phase.DRIVE_TO_TASK, Phase.PARK_AND_UNLOAD})


def has_authority(phase: Phase) -> bool:
    """Does the mission unit have guidance authority in this phase?"""
    return phase in MU_AUTHORITY


@dataclass(frozen=True)
class Inputs:
    commands: Annotated[tuple[OperatorCommand, ...], StreamIn(OperatorCommand)]
    vehicle_state: Annotated[tuple[State, ...], StreamIn(State)]
    cu_status: Annotated[tuple[ControlUnitStatus, ...], StreamIn(ControlUnitStatus)]
    battery: Annotated[tuple[Battery, ...], StreamIn(Battery)]
    brake: Annotated[tuple[BrakeCommand, ...], StreamIn(BrakeCommand)]


@dataclass(frozen=True)
class Outputs:
    mission: Annotated[tuple[Mission, ...], StreamOut(Mission)] = ()
    maneuver: Annotated[tuple[ManeuverRequest, ...], StreamOut(ManeuverRequest)] = ()
    verdicts: Annotated[tuple[CommandVerdict, ...], StreamOut(CommandVerdict)] = ()
    transitions: Annotated[tuple[PhaseChange, ...], StreamOut(PhaseChange)] = ()


@dataclass(frozen=True, slots=True)
class MissionState:
    phase: Phase = Phase.IDLE_AT_BASE
    task: Vec | None = None
    leg_start: Vec | None = None  # where the drive to the task began (for progress)
    last_command_id: int = 0
    # Latest observations.
    position: Vec | None = None
    speed: float = 0.0
    state_stamp: Time | None = None
    cu: Maneuver = Maneuver.HOLD
    cu_done: bool = False
    battery_low: bool = False  # latched: the sim battery does not recharge
    braked: bool = False  # latched: clearing needs E-16


def distance(a: Vec, b: Vec) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def judge(m: MissionState, cmd: OperatorCommand) -> tuple[MissionState, CommandResult]:
    """One operator command, on its own merits in the current phase (E-15)."""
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
            new = replace(m, task=(cmd.target[0], cmd.target[1]))
        case OperatorCommandKind.TASK if phase is Phase.DRIVE_TO_TASK:
            new = replace(m, task=(cmd.target[0], cmd.target[1]), leg_start=m.position)
        case OperatorCommandKind.ABORT if phase in (Phase.IDLE_AT_BASE, Phase.READY):
            new = replace(m, phase=Phase.IDLE_AT_BASE, task=None)
        case OperatorCommandKind.ABORT if phase in OUT_OF_BASE:
            new = replace(m, phase=Phase.RETURN_TO_BASE, task=None)
        case OperatorCommandKind.RETURN_TO_BASE if phase in OUT_OF_BASE:
            new = replace(m, phase=Phase.RETURN_TO_BASE)
        case OperatorCommandKind.UNLOAD_DONE if phase is Phase.PARK_AND_UNLOAD:
            new = replace(m, phase=Phase.RETURN_TO_BASE, task=None)
        case _:  # incl. CLEAR_FAULT: the control unit cannot clear a stop yet (E-16)
            pass
    if new is None:
        return m, CommandResult.DENIED
    return replace(new, last_command_id=cmd.command_id), CommandResult.ACCEPTED


@register("mission.state_machine")
@final
@dataclass(frozen=True, slots=True)
class MissionStateMachine(AbstractNode[MissionState, Inputs, Outputs]):
    base_x_m: float = 0.0
    base_y_m: float = 0.0
    arrive_radius_m: float = 0.5
    arrive_speed_mps: float = 0.2
    battery_low: float = 0.2  # state of charge below which Larry returns to base
    state_timeout_s: float = 0.5  # vehicle state older than this: control-unit link lost
    name: str = "mission"

    @property
    def base(self) -> Vec:
        return (self.base_x_m, self.base_y_m)

    @override
    def init(self) -> MissionState:
        return MissionState()

    @override
    def step(self, state: MissionState, inputs: Inputs, t: Time, /) -> tuple[MissionState, Outputs]:
        m = self.observe(state, inputs)
        verdicts: list[CommandVerdict] = []
        for cmd in inputs.commands:
            m, result = judge(m, cmd)
            verdicts.append(CommandVerdict(header=Header(stamp_ns=t), command_id=cmd.command_id, result=result))
        m = self.advance(m)
        changed = m.phase is not state.phase
        return m, Outputs(
            mission=(self.report(m, t),),
            maneuver=(ManeuverRequest(header=Header(stamp_ns=t), maneuver=MANEUVER[m.phase]),),
            verdicts=tuple(verdicts),
            transitions=(PhaseChange(header=Header(stamp_ns=t), previous=state.phase, phase=m.phase),) if changed else (),
        )

    def observe(self, m: MissionState, inputs: Inputs) -> MissionState:
        if inputs.vehicle_state:
            s = inputs.vehicle_state[-1]
            speed = math.hypot(s.velocity[0], s.velocity[1])
            m = replace(m, position=(s.position[0], s.position[1]), speed=speed, state_stamp=s.header.stamp_ns)
        if inputs.cu_status:
            c = inputs.cu_status[-1]
            m = replace(m, cu=Maneuver(c.maneuver), cu_done=c.done)
        low = m.battery_low or any(b.charge < self.battery_low for b in inputs.battery)
        braked = m.braked or any(b.engaged for b in inputs.brake)
        return replace(m, battery_low=low, braked=braked)

    def advance(self, m: MissionState) -> MissionState:
        """Transitions on events, not commands. At most one per tick."""
        if m.braked and m.phase is not Phase.CONTROLLED_STOP:
            return replace(m, phase=Phase.CONTROLLED_STOP)
        if m.battery_low and m.phase in OUT_OF_BASE:
            return replace(m, phase=Phase.RETURN_TO_BASE)
        if m.phase is Phase.LEAVE_BASE and m.cu is Maneuver.LEAVE_BASE and m.cu_done:
            return replace(m, phase=Phase.DRIVE_TO_TASK, leg_start=m.position)
        if m.phase is Phase.DRIVE_TO_TASK and m.task is not None and self.arrived(m, m.task):
            return replace(m, phase=Phase.PARK_AND_UNLOAD)
        if m.phase is Phase.RETURN_TO_BASE and self.arrived(m, self.base):
            return replace(m, phase=Phase.IDLE_AT_BASE, task=None)
        return m

    def arrived(self, m: MissionState, goal: Vec) -> bool:
        near = m.position is not None and distance(m.position, goal) < self.arrive_radius_m
        return near and m.speed < self.arrive_speed_mps

    def goal(self, m: MissionState) -> Vec | None:
        if m.phase is Phase.DRIVE_TO_TASK:
            return m.task
        if m.phase is Phase.RETURN_TO_BASE:
            return self.base
        return None

    def report(self, m: MissionState, t: Time) -> Mission:
        goal = self.goal(m)
        link_lost = m.state_stamp is not None and t - m.state_stamp > self.state_timeout_s * NS_PER_S
        flags = [
            (HealthFlag.BRAKE_ENGAGED, m.braked),
            (HealthFlag.BATTERY_LOW, m.battery_low),
            (HealthFlag.CONTROL_UNIT_LINK_LOST, link_lost),
        ]
        return Mission(
            header=Header(stamp_ns=t),
            phase=m.phase,
            has_goal=goal is not None,
            goal=goal or (0.0, 0.0),
            health=sum(int(flag) for flag, on in flags if on),
            progress=self.progress(m),
            last_command_id=m.last_command_id,
        )

    def progress(self, m: MissionState) -> float:
        if m.phase is not Phase.DRIVE_TO_TASK or m.task is None or m.leg_start is None or m.position is None:
            return math.nan
        total = distance(m.leg_start, m.task)
        if total == 0.0:
            return 1.0
        return min(1.0, max(0.0, 1.0 - distance(m.position, m.task) / total))
