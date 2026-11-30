"""Each node on its own: hand-made inputs and activations, no NodeRunner, no conductor. A fresh node per scenario."""

import math

import pytest

from fakes.nodes.link import Inputs as LinkIn
from fakes.nodes.link import Link
from fakes.nodes.link import Params as LinkParams
from larry.core.clock import NS_PER_S
from larry.core.message import Message
from larry.mavlink.codec import to_frame
from larry.messages import (
    Alarm,
    CommandResult,
    Distance,
    Header,
    Mission,
    Obstacle,
    OperatorCommand,
    OperatorCommandKind,
    Path,
    Phase,
    VehicleState,
)
from larry.nodes.safety.emergency_brake import EmergencyBrake
from larry.nodes.safety.emergency_brake import Inputs as BrakeIn
from larry.nodes.mission.state_machine import MissionStateMachine, Seen
from larry.nodes.perception.obstacle_fusion import Inputs as FusionIn
from larry.nodes.perception.obstacle_fusion import ObstacleFusion
from larry.nodes.perception.obstacle_fusion import Params as FusionParams
from larry.nodes.guidance.trajectory import Inputs as TrajIn
from larry.nodes.guidance.trajectory import Trajectory, along
from larry.core.ports import Latest
from larry.core.triggers import START, Activation, Cause, Missed, Tick, Wrote

S = NS_PER_S


def act(t_ns: float, *causes: Cause) -> Activation:
    return Activation(round(t_ns * S), frozenset(causes))


def latest[M: Message](value: M | None, t_ns: float = 0.0) -> Latest[M]:
    return Latest(value, None if value is None else round(t_ns * S), value is not None)


# --- emergency brake ---------------------------------------------------------------------------


def test_brake_engages_on_a_close_sample_and_latches() -> None:
    brake = EmergencyBrake()
    out = brake.step(BrakeIn((Distance(Header(1 * S), 4.0),)), act(1, Wrote("distance")))
    assert out.brake[0].engaged and out.alarms == {Alarm.OBSTACLE_TOO_CLOSE} and brake.engaged
    out = brake.step(BrakeIn((Distance(Header(2 * S), 1.0),)), act(2, Wrote("distance")))
    assert out.brake == ()  # once


def test_brake_on_silence_only_after_a_first_sample() -> None:
    out = EmergencyBrake().step(BrakeIn(()), act(0.25, Missed("distance")))
    assert out.brake == ()  # the sensor may still be starting
    brake = EmergencyBrake()
    _ = brake.step(BrakeIn((Distance(Header(0), 9.0),)), act(0, Wrote("distance")))
    out = brake.step(BrakeIn(()), act(0.25, Missed("distance")))
    assert out.brake[0].engaged and math.isnan(out.brake[0].distance_m)


# --- obstacle fusion ---------------------------------------------------------------------------


def test_fusion_takes_the_nearest_fresh_reading_and_goes_unknown_when_stale() -> None:
    fusion = ObstacleFusion(params=FusionParams(max_age_s=0.25))
    out = fusion.step(FusionIn((Distance(Header(1 * S), 8.0),), (Distance(Header(1 * S), 6.0),)), act(1, Wrote("lidar")))
    assert out.obstacle is not None and (out.obstacle.distance_m, out.obstacle.sources) == (6.0, 3)
    out = fusion.step(FusionIn((), ()), act(1.3, Missed("lidar")))
    assert out.obstacle is not None and math.isnan(out.obstacle.distance_m) and out.obstacle.sources == 0


# --- mission: the command table ------------------------------------------------------------------


@pytest.mark.parametrize(
    "phase,kind,result,after",
    [
        (Phase.IDLE_AT_BASE, OperatorCommandKind.START_UP, CommandResult.ACCEPTED, Phase.READY),
        (Phase.IDLE_AT_BASE, OperatorCommandKind.LEAVE_BASE, CommandResult.TEMPORARILY_REJECTED, Phase.IDLE_AT_BASE),
        (Phase.READY, OperatorCommandKind.LEAVE_BASE, CommandResult.ACCEPTED, Phase.LEAVE_BASE),
        (Phase.DRIVE_TO_TASK, OperatorCommandKind.START_UP, CommandResult.DENIED, Phase.DRIVE_TO_TASK),
        (Phase.DRIVE_TO_TASK, OperatorCommandKind.ABORT, CommandResult.ACCEPTED, Phase.RETURN_TO_BASE),
        (Phase.PARK_AND_UNLOAD, OperatorCommandKind.UNLOAD_DONE, CommandResult.ACCEPTED, Phase.RETURN_TO_BASE),
        (Phase.CONTROLLED_STOP, OperatorCommandKind.CLEAR_FAULT, CommandResult.DENIED, Phase.CONTROLLED_STOP),
    ],
)
def test_judge(phase: Phase, kind: OperatorCommandKind, result: CommandResult, after: Phase) -> None:
    mission = MissionStateMachine()
    mission.phase = phase
    got = mission.judge(OperatorCommand(Header(0), 1, kind, (0.0, 0.0)), Seen(None, 0.0))
    assert (got, mission.phase) == (result, after)


def test_battery_low_denies_start_up() -> None:
    mission = MissionStateMachine()
    mission.battery_low = True
    got = mission.judge(OperatorCommand(Header(0), 1, OperatorCommandKind.START_UP, (0.0, 0.0)), Seen(None, 0.0))
    assert got is CommandResult.DENIED


# --- trajectory ----------------------------------------------------------------------------------


def traj_inputs(t_state: float, phase: Phase = Phase.DRIVE_TO_TASK, obstacle_m: float = math.inf) -> TrajIn:
    return TrajIn(
        latest(Mission(Header(0), phase, True, (40.0, 0.0), 0, math.nan)),
        latest(Path(Header(0), True, (0.0, 0.0), (40.0, 0.0))),
        latest(VehicleState(Header(round(t_state * S)), (10.0, 0.0), (1.0, 0.0)), t_state),
        latest(Obstacle(Header(round(t_state * S)), obstacle_m, 3), t_state),
    )


def test_trajectory_cruises_along_the_path_and_holds_on_stale_state() -> None:
    traj = Trajectory()
    out = traj.step(traj_inputs(10.0), act(10.0, Tick("period")))
    assert out.guidance[0].velocity[0] == pytest.approx(2.0) and out.guidance[0].velocity[1] == pytest.approx(0.0)
    out = traj.step(traj_inputs(9.0), act(10.0, Tick("period")))  # state 1 s old
    assert tuple(out.guidance[0].velocity) == (0.0, 0.0)
    out = traj.step(traj_inputs(10.0, Phase.PARK_AND_UNLOAD), act(10.0, Tick("period")))
    assert out.guidance == ()  # no authority: write nothing


def test_trajectory_slows_for_an_obstacle_ahead() -> None:
    out = Trajectory().step(traj_inputs(10.0, obstacle_m=2.5), act(10.0, Tick("period")))
    assert 0.0 <= out.guidance[0].velocity[0] < 1.0


def test_along_corrects_cross_track_error() -> None:
    dx, dy = along((0.0, 0.0), (10.0, 0.0), (5.0, 1.0), lookahead=1.0)
    assert dx > 0.0 and dy < 0.0  # back toward the line


# --- link model ----------------------------------------------------------------------------------


def test_link_delays_drops_and_is_reproducible() -> None:
    frames = tuple(to_frame(bytes([i]), 0) for i in range(20))

    def deliver() -> tuple[int, list[int]]:
        link = Link(params=LinkParams(latency_s=0.1, jitter_s=0.05, loss=0.5, seed=3))  # a fresh link per run
        out = link.step(LinkIn(frames), act(0, START, Wrote("tx")))
        wake_ns = link.wake_at_ns()
        assert out.rx == () and wake_ns is not None and wake_ns >= round(0.1 * S)
        got: list[int] = []
        while wake_ns is not None:
            out = link.step(LinkIn(()), act(wake_ns / S))
            wake_ns = link.wake_at_ns()
            got += [f.data[0] for f in out.rx]
        return len(got), got

    n, got = deliver()
    assert 0 < n < 20  # some lost
    assert deliver() == (n, got)  # same seed, same losses and order
