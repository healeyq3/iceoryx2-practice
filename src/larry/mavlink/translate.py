"""larry messages <-> MAVLink messages. Pure functions, tested by round trips.

| larry | MAVLink | notes |
|---|---|---|
| Guidance | SET_POSITION_TARGET_LOCAL_NED | velocity only (type_mask), MAV_FRAME_LOCAL_NED |
| VehicleState | LOCAL_POSITION_NED | z = vz = 0 |
| BrakeCommand | COMMAND_LONG LARRY_CMD_EMERGENCY_BRAKE | param2 = distance |
| OperatorCommand | COMMAND_LONG LARRY_CMD_* | param5, param6 = task location |
| CommandVerdict | COMMAND_ACK | result_param2 = command ID; CommandResult = MAV_RESULT |
| ManeuverRequest | COMMAND_LONG LARRY_CMD_MANEUVER | param2 = maneuver |
| ControlUnitStatus | LARRY_CU_STATUS | |
| Mission (telemetry) | LARRY_STATUS | Phase -> LARRY_PHASE, health bits = LARRY_HEALTH |

Every COMMAND_LONG carries its command ID in param1 (reliable.py). Stamps go
through `time_boot_ms` (codec.to_ms / from_ms): millisecond resolution.
"""

import math

from larry.core.clock import Time
from larry.mavlink import dialect
from larry.mavlink.codec import Endpoint, MavMessage, from_ms, to_ms
from larry.messages import (
    BrakeCommand,
    CommandResult,
    ControlUnitStatus,
    Guidance,
    Header,
    HealthFlag,
    Maneuver,
    ManeuverRequest,
    OperatorCommand,
    OperatorCommandKind,
    Phase,
    VehicleState,
)

M = dialect  # short alias: this module names many dialect constants

# The message classes we translate (generated; attributes are typed from mavgen's __init__).
Heartbeat = M.MAVLink_heartbeat_message
CommandLong = M.MAVLink_command_long_message
CommandAck = M.MAVLink_command_ack_message
LocalPosition = M.MAVLink_local_position_ned_message
PositionTarget = M.MAVLink_set_position_target_local_ned_message
LarryStatus = M.MAVLink_larry_status_message
CuStatus = M.MAVLink_larry_cu_status_message

# Velocity setpoint: ignore position, acceleration, yaw, yaw rate.
VELOCITY_ONLY = (
    M.POSITION_TARGET_TYPEMASK_X_IGNORE
    | M.POSITION_TARGET_TYPEMASK_Y_IGNORE
    | M.POSITION_TARGET_TYPEMASK_Z_IGNORE
    | M.POSITION_TARGET_TYPEMASK_AX_IGNORE
    | M.POSITION_TARGET_TYPEMASK_AY_IGNORE
    | M.POSITION_TARGET_TYPEMASK_AZ_IGNORE
    | M.POSITION_TARGET_TYPEMASK_YAW_IGNORE
    | M.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
)

OPERATOR_COMMANDS: dict[OperatorCommandKind, int] = {
    OperatorCommandKind.START_UP: M.LARRY_CMD_START_UP,
    OperatorCommandKind.LEAVE_BASE: M.LARRY_CMD_LEAVE_BASE,
    OperatorCommandKind.TASK: M.LARRY_CMD_TASK,
    OperatorCommandKind.ABORT: M.LARRY_CMD_ABORT,
    OperatorCommandKind.RETURN_TO_BASE: M.LARRY_CMD_RETURN_TO_BASE,
    OperatorCommandKind.UNLOAD_DONE: M.LARRY_CMD_UNLOAD_DONE,
    OperatorCommandKind.CLEAR_FAULT: M.LARRY_CMD_CLEAR_FAULT,
}
_OPERATOR_KINDS = {v: k for k, v in OPERATOR_COMMANDS.items()}
"""MAV_CMD -> OperatorCommandKind (the inverse of OPERATOR_COMMANDS)."""

PHASES: dict[Phase, int] = {
    Phase.IDLE_AT_BASE: M.LARRY_PHASE_IDLE_AT_BASE,
    Phase.READY: M.LARRY_PHASE_READY,
    Phase.LEAVE_BASE: M.LARRY_PHASE_LEAVE_BASE,
    Phase.DRIVE_TO_TASK: M.LARRY_PHASE_DRIVE_TO_TASK,
    Phase.PARK_AND_UNLOAD: M.LARRY_PHASE_PARK_AND_UNLOAD,
    Phase.RETURN_TO_BASE: M.LARRY_PHASE_RETURN_TO_BASE,
    Phase.CONTROLLED_STOP: M.LARRY_PHASE_CONTROLLED_STOP,
}
MANEUVERS: dict[Maneuver, int] = {
    Maneuver.HOLD: M.LARRY_MANEUVER_HOLD,
    Maneuver.FOLLOW_GUIDANCE: M.LARRY_MANEUVER_FOLLOW_GUIDANCE,
    Maneuver.LEAVE_BASE: M.LARRY_MANEUVER_LEAVE_BASE,
    Maneuver.PARK: M.LARRY_MANEUVER_PARK,
}
_MANEUVERS = {v: k for k, v in MANEUVERS.items()}
"""LARRY_MANEUVER -> Maneuver (the inverse of MANEUVERS)."""
RESULTS: dict[CommandResult, int] = {
    CommandResult.ACCEPTED: M.MAV_RESULT_ACCEPTED,
    CommandResult.TEMPORARILY_REJECTED: M.MAV_RESULT_TEMPORARILY_REJECTED,
    CommandResult.DENIED: M.MAV_RESULT_DENIED,
}
HEALTH: dict[HealthFlag, int] = {
    HealthFlag.OBSTACLE_TOO_CLOSE: M.LARRY_HEALTH_OBSTACLE_TOO_CLOSE,
    HealthFlag.BRAKE_ENGAGED: M.LARRY_HEALTH_BRAKE_ENGAGED,
    HealthFlag.CONTROL_UNIT_LINK_LOST: M.LARRY_HEALTH_CONTROL_UNIT_LINK_LOST,
    HealthFlag.BATTERY_LOW: M.LARRY_HEALTH_BATTERY_LOW,
    HealthFlag.OPERATOR_LINK_LOST: M.LARRY_HEALTH_OPERATOR_LINK_LOST,
}

type Params = tuple[float, float, float, float, float, float]  # param2..param7 (param1 is the command ID)
NO_PARAMS: Params = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


# --- guidance ------------------------------------------------------------------------


def guidance_to_mavlink(g: Guidance, target: Endpoint) -> PositionTarget:
    """A velocity-only SET_POSITION_TARGET_LOCAL_NED to `target` (z and all other fields 0)."""
    vx, vy = g.velocity
    return PositionTarget(
        to_ms(g.header.stamp_ns), target.system, target.component, M.MAV_FRAME_LOCAL_NED, VELOCITY_ONLY,
        0.0, 0.0, 0.0, vx, vy, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    )  # fmt: skip


def guidance_from_mavlink(m: PositionTarget, near: Time) -> Guidance | None:
    """None unless it is a velocity setpoint in the local frame (the only kind Larry sends).

    `near` is the receive time; it undoes the wrap of `time_boot_ms` (codec.from_ms).
    """
    if m.coordinate_frame != M.MAV_FRAME_LOCAL_NED or m.type_mask != VELOCITY_ONLY:
        return None
    return Guidance(header=Header(stamp_ns=from_ms(m.time_boot_ms, near)), velocity=(m.vx, m.vy))


# --- state ---------------------------------------------------------------------------


def state_to_mavlink(s: VehicleState) -> LocalPosition:
    """LOCAL_POSITION_NED with z = vz = 0."""
    (x, y), (vx, vy) = s.position, s.velocity
    return LocalPosition(to_ms(s.header.stamp_ns), x, y, 0.0, vx, vy, 0.0)


def state_from_mavlink(m: LocalPosition, near: Time) -> VehicleState:
    """VehicleState from LOCAL_POSITION_NED (z and vz dropped). `near`: the receive time (codec.from_ms)."""
    return VehicleState(header=Header(stamp_ns=from_ms(m.time_boot_ms, near)), position=(m.x, m.y), velocity=(m.vx, m.vy))


# --- commands ------------------------------------------------------------------------


def command_long(command: int, command_id: int, params: Params, confirmation: int, target: Endpoint) -> CommandLong:
    """A COMMAND_LONG with the command ID in param1. `confirmation` (retransmissions) saturates at 255."""
    return CommandLong(target.system, target.component, command, min(confirmation, 255), float(command_id), *params)


def command_id(m: CommandLong | CommandAck) -> int:
    """The command ID of a COMMAND_LONG (param1) or COMMAND_ACK (result_param2)."""
    return int(m.result_param2) if isinstance(m, CommandAck) else int(m.param1)


def ack(m: CommandLong, result: int) -> CommandAck:
    """The COMMAND_ACK for a received COMMAND_LONG, addressed to its sender."""
    return ack_to(m.command, command_id(m), result, sender(m))


def ack_to(command: int, cid: int, result: int, to: Endpoint) -> CommandAck:
    """A COMMAND_ACK for command ID `cid` with MAV_RESULT `result` (progress 255: not used)."""
    return CommandAck(command, result, 255, cid, to.system, to.component)


def sender(m: MavMessage) -> Endpoint:
    """The system/component that sent `m` (from the frame header)."""
    return Endpoint(m.get_srcSystem(), m.get_srcComponent())


def brake_params(b: BrakeCommand) -> tuple[int, Params]:
    """(MAV_CMD, params) for an emergency brake: param2 = distance (m; NaN on a sensor timeout)."""
    return M.LARRY_CMD_EMERGENCY_BRAKE, (b.distance_m, 0.0, 0.0, 0.0, 0.0, 0.0)


def brake_from_mavlink(m: CommandLong, t: Time) -> BrakeCommand | None:
    """A COMMAND_LONG carries no time: the brake is stamped with the receive time `t`."""
    if m.command != M.LARRY_CMD_EMERGENCY_BRAKE:
        return None
    return BrakeCommand(header=Header(stamp_ns=t), engaged=True, distance_m=m.param2)


def operator_params(c: OperatorCommand) -> tuple[int, Params]:
    """(MAV_CMD, params) for an operator command: param5, param6 = target (x, y). `c.command_id` is not used."""
    x, y = c.target
    return OPERATOR_COMMANDS[OperatorCommandKind(c.kind)], (0.0, 0.0, 0.0, x, y, 0.0)


def operator_from_mavlink(m: CommandLong, t: Time) -> OperatorCommand | None:
    """None unless it is a LARRY_CMD_* operator command. Stamped with the receive time; target (0, 0) unless TASK."""
    kind = _OPERATOR_KINDS.get(m.command)
    if kind is None:
        return None
    target = (m.param5, m.param6) if kind is OperatorCommandKind.TASK else (0.0, 0.0)
    return OperatorCommand(header=Header(stamp_ns=t), command_id=command_id(m), kind=kind, target=target)


# --- authority handover (docs/mission.md) ----------------------------------------------


def maneuver_params(r: ManeuverRequest) -> tuple[int, Params]:
    """(MAV_CMD, params) for a maneuver request: param2 = LARRY_MANEUVER."""
    return M.LARRY_CMD_MANEUVER, (float(MANEUVERS[Maneuver(r.maneuver)]), 0.0, 0.0, 0.0, 0.0, 0.0)


def maneuver_from_mavlink(m: CommandLong, t: Time) -> ManeuverRequest | None:
    """None unless it is a LARRY_CMD_MANEUVER with a known maneuver. Stamped with the receive time."""
    maneuver = _MANEUVERS.get(int(m.param2)) if m.command == M.LARRY_CMD_MANEUVER else None
    return None if maneuver is None else ManeuverRequest(header=Header(stamp_ns=t), maneuver=maneuver)


def cu_status_to_mavlink(s: ControlUnitStatus) -> CuStatus:
    """LARRY_CU_STATUS: the executed maneuver and `done`."""
    return CuStatus(to_ms(s.header.stamp_ns), MANEUVERS[Maneuver(s.maneuver)], int(s.done))


def cu_status_from_mavlink(m: CuStatus, near: Time) -> ControlUnitStatus | None:
    """None if the maneuver is unknown. `near`: the receive time (codec.from_ms)."""
    maneuver = _MANEUVERS.get(m.maneuver)
    if maneuver is None:
        return None
    return ControlUnitStatus(header=Header(stamp_ns=from_ms(m.time_boot_ms, near)), maneuver=maneuver, done=bool(m.done))


# --- heartbeat and telemetry -----------------------------------------------------------


def heartbeat(mav_type: int, custom_mode: int = 0) -> Heartbeat:
    """A HEARTBEAT from a component of type `mav_type` (MAV_TYPE_*): no autopilot, state ACTIVE."""
    return Heartbeat(mav_type, M.MAV_AUTOPILOT_INVALID, 0, custom_mode, M.MAV_STATE_ACTIVE, 3)


def status(t: Time, *, phase: int, health: int, last_command_id: int, obstacle_m: float = math.nan, progress: float = math.nan) -> LarryStatus:
    """LARRY_STATUS telemetry. `phase` is a LARRY_PHASE and `health` LARRY_HEALTH bits (already translated).

    NaN `obstacle_m`: no obstacle picture. NaN `progress`: no task progress.
    """
    return LarryStatus(to_ms(t), last_command_id, progress, obstacle_m, phase, health)


def health_to_mavlink(bits: int) -> int:
    """HealthFlag bits -> LARRY_HEALTH bits. Unknown bits are dropped."""
    return sum(v for flag, v in HEALTH.items() if bits & flag)
