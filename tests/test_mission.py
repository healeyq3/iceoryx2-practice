"""Step 5: the pure logic of the mission nodes (state machine, planner, fusion),
the verdict-carrying acks, the handover messages, and the fakes' new parts.
End-to-end scenarios: tests/test_sim.py and tests/test_mavlink.py."""

import math
from typing import Any

import pytest

from fakes.nodes.control_unit import FakeControlUnit, Memory
from fakes.nodes.control_unit import Inputs as CuInputs
from fakes.nodes.control_unit import Outputs as CuOutputs
from fakes.nodes.cu_link import ControlUnitLink
from fakes.nodes.cu_link import Inputs as LinkInputs
from fakes.nodes.operator import BusInputs, FakeBusOperator
from fakes.operator import OperatorState, step as operator_step
from larry.clock import NS_PER_S, Time
from larry.mavlink import dialect
from larry.mavlink.codec import CONTROL_UNIT, MISSION_UNIT, OPERATOR, decode, encode, pack, unpack
from larry.mavlink.reliable import Replies
from larry.mavlink.translate import (
    HEALTH,
    PHASES,
    RESULTS,
    CommandAck,
    command_id,
    Params,
    command_long,
    cu_status_from_mavlink,
    cu_status_to_mavlink,
    heartbeat,
    maneuver_from_mavlink,
    maneuver_params,
    operator_params,
)
from larry.messages import (
    Battery,
    BrakeCommand,
    CommandResult,
    CommandVerdict,
    ControlUnitStatus,
    Distance,
    Header,
    HealthFlag,
    Maneuver,
    ManeuverRequest,
    Mission,
    Obstacle,
    OperatorCommand,
    OperatorCommandKind,
    Phase,
    State,
)
from larry.mavlink.codec import Endpoint
from larry.mavlink.translate import CommandLong, CuStatus
from larry.nodes.mission import MANEUVER, Inputs, MissionState, MissionStateMachine, Outputs, judge
from larry.nodes.obstacle_fusion import LIDAR, ULTRASONIC, fuse
from larry.nodes.planner import Inputs as PlannerInputs
from larry.nodes.planner import Latest, StraightLinePlanner, limit_forward, toward

K = OperatorCommandKind
P = Phase
S = NS_PER_S


def cmd(kind: OperatorCommandKind, cid: int = 1, target: tuple[float, float] = (0.0, 0.0)) -> OperatorCommand:
    return OperatorCommand(command_id=cid, kind=kind, target=target)


def at(phase: Phase, **kw: Any) -> MissionState:
    return MissionState(phase=phase, **kw)


# --- the state machine: commands ---------------------------------------------------------


@pytest.mark.parametrize(
    "phase,kind,result,after",
    [
        (P.IDLE_AT_BASE, K.START_UP, CommandResult.ACCEPTED, P.READY),
        (P.READY, K.START_UP, CommandResult.DENIED, P.READY),
        (P.READY, K.LEAVE_BASE, CommandResult.ACCEPTED, P.LEAVE_BASE),
        (P.IDLE_AT_BASE, K.LEAVE_BASE, CommandResult.TEMPORARILY_REJECTED, P.IDLE_AT_BASE),  # E-15
        (P.DRIVE_TO_TASK, K.LEAVE_BASE, CommandResult.DENIED, P.DRIVE_TO_TASK),
        (P.READY, K.ABORT, CommandResult.ACCEPTED, P.IDLE_AT_BASE),
        (P.DRIVE_TO_TASK, K.ABORT, CommandResult.ACCEPTED, P.RETURN_TO_BASE),
        (P.LEAVE_BASE, K.RETURN_TO_BASE, CommandResult.ACCEPTED, P.RETURN_TO_BASE),
        (P.IDLE_AT_BASE, K.RETURN_TO_BASE, CommandResult.DENIED, P.IDLE_AT_BASE),
        (P.PARK_AND_UNLOAD, K.UNLOAD_DONE, CommandResult.ACCEPTED, P.RETURN_TO_BASE),
        (P.DRIVE_TO_TASK, K.UNLOAD_DONE, CommandResult.DENIED, P.DRIVE_TO_TASK),
        (P.CONTROLLED_STOP, K.CLEAR_FAULT, CommandResult.DENIED, P.CONTROLLED_STOP),  # E-16
        (P.CONTROLLED_STOP, K.RETURN_TO_BASE, CommandResult.DENIED, P.CONTROLLED_STOP),
        (P.RETURN_TO_BASE, K.TASK, CommandResult.DENIED, P.RETURN_TO_BASE),
    ],
)
def test_judge(phase: Phase, kind: OperatorCommandKind, result: CommandResult, after: Phase) -> None:
    m, got = judge(at(phase), cmd(kind, cid=7))
    assert (got, m.phase) == (result, after)
    assert m.last_command_id == (7 if result is CommandResult.ACCEPTED else 0)


@pytest.mark.parametrize("phase", [P.IDLE_AT_BASE, P.READY, P.LEAVE_BASE, P.DRIVE_TO_TASK])
def test_task_is_accepted_before_and_while_driving(phase: Phase) -> None:
    m, got = judge(at(phase, position=(1.0, 0.0)), cmd(K.TASK, target=(30.0, 5.0)))
    assert got is CommandResult.ACCEPTED and m.task == (30.0, 5.0) and m.phase is phase


def test_a_low_battery_refuses_a_new_mission() -> None:
    assert judge(at(P.IDLE_AT_BASE, battery_low=True), cmd(K.START_UP))[1] is CommandResult.DENIED
    assert judge(at(P.READY, battery_low=True), cmd(K.LEAVE_BASE))[1] is CommandResult.DENIED


# --- the state machine: events, outputs ------------------------------------------------------

SM = MissionStateMachine()


def inputs(
    commands: tuple[OperatorCommand, ...] = (),
    position: tuple[float, float] | None = None,
    speed: float = 0.0,
    cu: tuple[Maneuver, bool] | None = None,
    charge: float | None = None,
    brake: bool = False,
    stamp: Time = 0,
) -> Inputs:
    state = () if position is None else (State(header=Header(stamp_ns=stamp), position=position, velocity=(speed, 0.0)),)
    status = () if cu is None else (ControlUnitStatus(maneuver=cu[0], done=cu[1]),)
    battery = () if charge is None else (Battery(charge=charge),)
    return Inputs(commands, state, status, battery, (BrakeCommand(engaged=True),) if brake else ())


def run(m: MissionState, i: Inputs, t: Time = 0) -> tuple[MissionState, Outputs]:
    return SM.step(m, i, t)


def test_leave_base_complete_hands_authority_to_the_mission_unit() -> None:
    m, out = run(at(P.LEAVE_BASE, task=(20.0, 0.0)), inputs(position=(3.0, 0.0), cu=(Maneuver.LEAVE_BASE, False)))
    assert m.phase is P.LEAVE_BASE and Maneuver(out.maneuver[0].maneuver) is Maneuver.LEAVE_BASE
    m, out = run(m, inputs(cu=(Maneuver.LEAVE_BASE, True)))
    assert m.phase is P.DRIVE_TO_TASK and m.leg_start == (3.0, 0.0)
    assert Maneuver(out.maneuver[0].maneuver) is Maneuver.FOLLOW_GUIDANCE
    [change] = out.transitions
    assert (P(change.previous), P(change.phase)) == (P.LEAVE_BASE, P.DRIVE_TO_TASK)
    [mission] = out.mission
    assert mission.has_goal and tuple(mission.goal) == (20.0, 0.0) and mission.progress == 0.0


def test_a_stale_done_from_another_maneuver_does_not_complete_leave_base() -> None:
    m, _ = run(at(P.LEAVE_BASE), inputs(cu=(Maneuver.PARK, True)))
    assert m.phase is P.LEAVE_BASE


def test_arrival_needs_the_radius_and_a_low_speed() -> None:
    drive = at(P.DRIVE_TO_TASK, task=(10.0, 0.0), leg_start=(0.0, 0.0))
    assert run(drive, inputs(position=(9.8, 0.0), speed=1.0))[0].phase is P.DRIVE_TO_TASK  # too fast
    assert run(drive, inputs(position=(9.0, 0.0), speed=0.0))[0].phase is P.DRIVE_TO_TASK  # too far
    m, out = run(drive, inputs(position=(9.8, 0.0), speed=0.1))
    assert m.phase is P.PARK_AND_UNLOAD and Maneuver(out.maneuver[0].maneuver) is Maneuver.PARK
    m, _ = run(at(P.RETURN_TO_BASE, task=None), inputs(position=(0.1, 0.0), speed=0.1))
    assert m.phase is P.IDLE_AT_BASE


def test_battery_low_returns_to_base_and_latches() -> None:
    m, out = run(at(P.DRIVE_TO_TASK, task=(10.0, 0.0)), inputs(charge=0.19))
    assert m.phase is P.RETURN_TO_BASE and m.battery_low
    [mission] = out.mission
    assert tuple(mission.goal) == (0.0, 0.0) and mission.health & HealthFlag.BATTERY_LOW
    m, _ = run(m, inputs(charge=0.5))  # a noisy reading back above the threshold changes nothing
    assert m.battery_low


def test_the_emergency_brake_is_a_fault_controlled_stop() -> None:
    m, out = run(at(P.DRIVE_TO_TASK, task=(10.0, 0.0)), inputs(brake=True))
    assert m.phase is P.CONTROLLED_STOP and Maneuver(out.maneuver[0].maneuver) is Maneuver.HOLD
    assert out.mission[0].health & HealthFlag.BRAKE_ENGAGED and not out.mission[0].has_goal


def test_commands_in_one_tick_are_judged_in_order_and_each_gets_a_verdict() -> None:
    m, out = run(at(P.IDLE_AT_BASE), inputs(commands=(cmd(K.START_UP, 1), cmd(K.LEAVE_BASE, 2), cmd(K.START_UP, 3))))
    assert m.phase is P.LEAVE_BASE
    assert [(v.command_id, CommandResult(v.result)) for v in out.verdicts] == [
        (1, CommandResult.ACCEPTED), (2, CommandResult.ACCEPTED), (3, CommandResult.DENIED),
    ]  # fmt: skip
    assert out.mission[0].last_command_id == 2


def test_stale_vehicle_state_reports_the_control_unit_link_lost() -> None:
    m, out = run(MissionState(), inputs(position=(0.0, 0.0), stamp=0), 0)
    assert not out.mission[0].health & HealthFlag.CONTROL_UNIT_LINK_LOST
    _, out = run(m, inputs(), S)  # 1 s without a state
    assert out.mission[0].health & HealthFlag.CONTROL_UNIT_LINK_LOST


def test_every_phase_has_a_maneuver_and_the_mu_has_authority_in_two() -> None:
    assert set(MANEUVER) == set(Phase)
    assert {p for p, mv in MANEUVER.items() if mv is Maneuver.FOLLOW_GUIDANCE} == {P.DRIVE_TO_TASK, P.RETURN_TO_BASE}


# --- the planner --------------------------------------------------------------------------------


def test_toward_cruises_then_slows_to_stop_at_the_goal() -> None:
    assert toward((100.0, 0.0), (0.0, 0.0), 2.0, 0.5, 0.5) == (2.0, 0.0)
    vx, vy = toward((0.0, 10.0), (0.0, 9.0), 2.0, 0.5, 0.5)  # 1 m to go: linear final approach
    assert vx == 0.0 and vy == pytest.approx(0.5)
    assert toward((1.0, 1.0), (1.0, 1.0), 2.0, 0.5, 0.5) == (0.0, 0.0)


@pytest.mark.parametrize(
    "v,obstacle,expected",
    [
        ((2.0, 0.5), math.inf, (2.0, 0.5)),  # nothing in range
        ((2.0, 0.5), 3.0, (1.0, 0.5)),  # sqrt(2 * 0.5 * (3 - 2))
        ((2.0, 0.5), 1.0, (0.0, 0.5)),  # inside the margin
        ((-2.0, 0.0), 1.0, (-2.0, 0.0)),  # backing away: the obstacle is ahead, not behind
        ((2.0, 0.0), math.nan, (0.0, 0.0)),  # no fresh picture: no forward motion
    ],
)
def test_limit_forward(v: tuple[float, float], obstacle: float, expected: tuple[float, float]) -> None:
    assert limit_forward(v, obstacle, 2.0, 0.5) == pytest.approx(expected)


def planner_inputs(phase: Phase, vehicle_stamp: Time = 0, obstacle_m: float = math.inf) -> PlannerInputs:
    mission = Mission(phase=phase, has_goal=True, goal=(20.0, 0.0))
    vehicle = State(header=Header(stamp_ns=vehicle_stamp), position=(0.0, 0.0))
    obstacle = Obstacle(header=Header(stamp_ns=vehicle_stamp), distance_in_meters=obstacle_m, sources=3)
    return PlannerInputs((mission,), (vehicle,), (obstacle,))


def test_the_planner_publishes_only_with_authority() -> None:
    planner = StraightLinePlanner()
    for phase in Phase:
        _, out = planner.step(Latest(), planner_inputs(phase), 0)
        assert bool(out.guidance) == (phase in (P.DRIVE_TO_TASK, P.RETURN_TO_BASE)), phase
    _, out = planner.step(Latest(), planner_inputs(P.DRIVE_TO_TASK), 0)
    assert tuple(out.guidance[0].velocity) == (2.0, 0.0)


def test_the_planner_holds_when_the_vehicle_state_is_stale() -> None:
    _, out = StraightLinePlanner().step(Latest(), planner_inputs(P.DRIVE_TO_TASK, vehicle_stamp=0), S)
    assert tuple(out.guidance[0].velocity) == (0.0, 0.0)


def test_the_planner_keeps_the_latest_inputs() -> None:
    planner = StraightLinePlanner()
    latest, _ = planner.step(Latest(), planner_inputs(P.DRIVE_TO_TASK), 0)
    _, out = planner.step(latest, PlannerInputs((), (), ()), S // 10)  # nothing new this tick
    assert tuple(out.guidance[0].velocity) == (2.0, 0.0)


# --- fusion ---------------------------------------------------------------------------------------


def d(m: float, stamp: Time) -> Distance:
    return Distance(header=Header(stamp_ns=stamp), distance_in_meters=m)


MAX_AGE = S // 4


def test_fusion_takes_the_nearest_fresh_reading() -> None:
    o = fuse([(ULTRASONIC, d(6.0, S)), (LIDAR, d(5.5, S - S // 10))], S, MAX_AGE)
    assert (o.distance_in_meters, o.sources, o.header.stamp_ns) == (5.5, ULTRASONIC | LIDAR, S - S // 10)


def test_fusion_drops_stale_sources_and_says_unknown_when_none_is_left() -> None:
    o = fuse([(ULTRASONIC, d(1.0, 0)), (LIDAR, d(math.inf, S))], S, MAX_AGE)
    assert (o.distance_in_meters, o.sources) == (math.inf, LIDAR)  # the stale 1 m is ignored
    o = fuse([(ULTRASONIC, d(1.0, 0)), (LIDAR, None)], S, MAX_AGE)
    assert math.isnan(o.distance_in_meters) and o.sources == 0


# --- acks that carry the verdict (E-14) ---------------------------------------------------------


def long(command: tuple[int, Params], cid: int, target: Endpoint) -> CommandLong:
    """A COMMAND_LONG from (MAV_CMD, params) and a command ID."""
    return command_long(command[0], cid, command[1], 0, target)


def wire[M](msg: M, src: Endpoint, kind: type[M]) -> M:
    """`msg` encoded and decoded again."""
    out = decode(encode(msg, src, 0))  # pyright: ignore[reportArgumentType]
    assert isinstance(out, kind)
    return out


def received(cid: int, kind: OperatorCommandKind = K.START_UP) -> CommandLong:
    return wire(long(operator_params(cmd(kind)), cid, MISSION_UNIT), OPERATOR, CommandLong)


def test_replies_deliver_once_wait_for_the_verdict_and_reack_copies() -> None:
    r, deliver, now = Replies().receive(received(1))
    assert deliver and now is None  # delivered; no ack before the verdict
    r, deliver, now = r.receive(received(1))
    assert not deliver and now is None  # a copy while pending: silence (the operator retries)
    r, reply = r.answer(1, dialect.MAV_RESULT_ACCEPTED)
    assert reply is not None and (command_id(reply), reply.result, reply.target_system) == (1, 0, OPERATOR.system)
    r, deliver, now = r.receive(received(1))
    assert not deliver and now is not None and now.result == dialect.MAV_RESULT_ACCEPTED  # re-ack, not redeliver


def test_replies_redeliver_after_temporarily_rejected() -> None:
    r, _, _ = Replies().receive(received(2, K.LEAVE_BASE))
    r, reply = r.answer(2, dialect.MAV_RESULT_TEMPORARILY_REJECTED)
    assert reply is not None and reply.result == dialect.MAV_RESULT_TEMPORARILY_REJECTED
    _, deliver, _ = r.receive(received(2, K.LEAVE_BASE))
    assert deliver  # "retry later": the retry is judged again
    assert r.answer(99, 0) == (r, None)  # a verdict for nothing awaited


def test_the_operator_keeps_retrying_a_temporarily_rejected_command() -> None:
    from fakes.operator import Order

    state, _, _ = operator_step(OperatorState(), (), [Order(K.LEAVE_BASE)], 0, retry_s=1.0, heartbeat_s=1.0)
    reject = CommandAck(dialect.LARRY_CMD_LEAVE_BASE, dialect.MAV_RESULT_TEMPORARILY_REJECTED, 255, 1, 255, 190)
    _, frames = pack([reject], MISSION_UNIT, 0, 0)
    state, _, events = operator_step(state, frames, [], 1, retry_s=1.0, heartbeat_s=1.0)
    assert state.outbox.pending and "TEMPORARILY_REJECTED (will retry)" in events[0]


def test_the_bus_operator_resends_after_temporarily_rejected() -> None:
    op = FakeBusOperator(script="0 leave_base", retry_s=0.5)
    state, out = op.step(op.init(), BusInputs(()), 0)
    [sent] = out.commands
    no = CommandVerdict(command_id=sent.command_id, result=CommandResult.TEMPORARILY_REJECTED)
    state, out = op.step(state, BusInputs((no,)), S // 10)
    assert out.commands == ()
    state, out = op.step(state, BusInputs(()), S // 2 + S // 10)
    assert [(c.command_id, K(c.kind)) for c in out.commands] == [(1, K.LEAVE_BASE)]
    _, out = op.step(state, BusInputs(()), S)
    assert out.commands == ()  # once per rejection


# --- MAVLink: the handover messages -----------------------------------------------------------------


def test_maneuver_and_cu_status_round_trip() -> None:
    for mv in Maneuver:
        sent = wire(long(maneuver_params(ManeuverRequest(maneuver=mv)), 5, CONTROL_UNIT), MISSION_UNIT, CommandLong)
        got = maneuver_from_mavlink(sent, 7)
        assert got is not None and Maneuver(got.maneuver) is mv and got.header.stamp_ns == 7
        s = ControlUnitStatus(header=Header(stamp_ns=3 * S), maneuver=mv, done=True)
        assert cu_status_from_mavlink(wire(cu_status_to_mavlink(s), CONTROL_UNIT, CuStatus), 3 * S) == s


def test_larry_enums_match_the_dialect_values() -> None:
    # Phases, results and health bits keep the same numbers on both sides (the IDL comments say so).
    assert all(int(p) == v for p, v in PHASES.items())
    assert all(int(r) == v for r, v in RESULTS.items())
    assert all(int(h) == v for h, v in HEALTH.items())


def test_the_cu_link_applies_the_newest_maneuver_only() -> None:
    link = ControlUnitLink()
    hb = heartbeat(dialect.MAV_TYPE_ONBOARD_CONTROLLER)
    follow = long(maneuver_params(ManeuverRequest(maneuver=Maneuver.FOLLOW_GUIDANCE)), 3, CONTROL_UNIT)
    park = long(maneuver_params(ManeuverRequest(maneuver=Maneuver.PARK)), 4, CONTROL_UNIT)
    _, frames = pack([hb, park, follow], MISSION_UNIT, 0, 0)  # #3 overtaken by #4 on the link
    state, out = link.step(link.init(), LinkInputs(frames, (), ()), 0)
    assert Maneuver(out.maneuver[0].maneuver) is Maneuver.PARK and state.maneuver_id == 4
    acks = [command_id(m) for m in unpack(out.downlink) if isinstance(m, CommandAck)]
    assert acks == [4, 3]  # both acked


# --- the fake control unit's maneuvers -----------------------------------------------------------


def cu_step(
    cu: FakeControlUnit, mem: Memory, maneuver: Maneuver | None, x: float, vx: float, guidance: float | None = None
) -> tuple[Memory, CuOutputs]:
    from larry.messages import Guidance

    g = () if guidance is None else (Guidance(velocity=(guidance, 0.0)),)
    r = () if maneuver is None else (ManeuverRequest(maneuver=maneuver),)
    return cu.step(mem, CuInputs(g, (), r, (State(position=(x, 0.0), velocity=(vx, 0.0)),)), 0)


def test_leave_base_drives_out_stops_and_reports_done() -> None:
    cu = FakeControlUnit(leave_distance_m=3.0, leave_speed_mps=1.0)
    mem, out = cu_step(cu, Memory(), Maneuver.LEAVE_BASE, 0.0, 0.0)
    assert out.actuation[0].acceleration[0] > 0 and not out.status[0].done and mem.origin == (0.0, 0.0)
    mem, out = cu_step(cu, mem, None, 3.1, 0.5)
    assert out.actuation[0].acceleration[0] < 0 and not out.status[0].done  # there: stopping
    _, out = cu_step(cu, mem, None, 3.3, 0.0)
    assert out.status[0].done and Maneuver(out.status[0].maneuver) is Maneuver.LEAVE_BASE


def test_guidance_counts_only_in_follow_guidance() -> None:
    cu = FakeControlUnit()
    _, out = cu_step(cu, Memory(), Maneuver.HOLD, 0.0, 0.0, guidance=2.0)
    assert out.actuation[0].acceleration[0] == 0.0
    mem, out = cu_step(cu, Memory(), Maneuver.FOLLOW_GUIDANCE, 0.0, 0.0, guidance=2.0)
    assert out.actuation[0].acceleration[0] > 0
    mem, out = cu_step(cu, mem, Maneuver.PARK, 0.0, 0.0)  # a maneuver change drops the old setpoint
    assert mem.setpoint == (0.0, 0.0) and out.actuation[0].acceleration[0] == 0.0
