"""The sim world, the fake control unit and the mission logic close the loop (configs/sim.toml).

End-to-end lockstep scenarios (step 5): the obstacle case (sim.toml), the
battery-low case (battery_low.toml), and a whole delivery (an override)."""

import itertools
import os
import re
import subprocess
import sys
from pathlib import Path
from typing import Any

import iceoryx2 as iox2
import pytest

from fakes.nodes.control_unit import FakeControlUnit, Memory
from fakes.nodes.control_unit import Inputs as CuInputs
from fakes.nodes.sim_world import SimWorld
from larry.clock import NS_PER_S, ManualClock
from larry.config import ConfigError, load
from larry.messages import BrakeCommand, DistanceEvent, Header, HealthEvent, Maneuver, ManeuverRequest, Phase, State
from larry.nodes.emergency_brake import EmergencyBrake
from larry.registry import register
from larry.runtime import TickRecord, run_lockstep
from larry.transports.iox import IoxLockstepTransport, IoxTransport
from larry.transports.memory import Bus
from larry.transports.zeromq import Network

ROOT = Path(__file__).resolve().parents[1]
BASE, SIM = ROOT / "configs" / "larry.toml", ROOT / "configs" / "sim.toml"
BATTERY = ROOT / "configs" / "battery_low.toml"
PERIOD = NS_PER_S // 10
_unique = itertools.count()


def transports(kind: str) -> Any:
    if kind == "memory":
        return Bus().transport
    if kind == "zmq":
        return Network(lockstep=True).transport
    if kind == "iceoryx2-lockstep":
        namespace = f"sim_{next(_unique)}/"
        return lambda name: IoxLockstepTransport(name, namespace, iox2.ServiceType.Local)
    return lambda name: IoxTransport(f"{name}_sim_{next(_unique)}", iox2.ServiceType.Local)


def sim_trace(
    kind: str = "memory", ticks: int = 250, override: dict[str, Any] | None = None, overlays: tuple[Path, ...] = (SIM,)
) -> list[TickRecord]:
    make = transports(kind)
    instances = load(BASE, *overlays, override=override).graph.instances
    trace: list[TickRecord] = []
    run_lockstep([(i, make(i.name)) for i in instances], ManualClock(), PERIOD, ticks, on_tick=trace.append)
    return trace


def truths(trace: list[TickRecord]) -> list[State]:
    return [s for r in trace if r.node == "ultrasonic_sensor" for s in r.outputs.truth]


def phases(trace: list[TickRecord]) -> list[Phase]:
    return [Phase(c.phase) for r in trace if r.node == "mission" for c in r.outputs.transitions]


def transition_tick(trace: list[TickRecord], phase: Phase) -> int:
    return next(r.k for r in trace if r.node == "mission" for c in r.outputs.transitions if c.phase == phase)


def seeds(seed: int) -> dict[str, Any]:
    return {"nodes": {"ultrasonic_sensor": {"params": {"seed": seed}}, "control_unit": {"params": {"seed": seed}}}}


# --- scenario 1 (sim.toml): leave base, drive, the obstacle brake case ----------------------


def test_obstacle_case_leaves_base_drives_brakes_and_stops_before_the_wall() -> None:
    trace = sim_trace()
    wall = load(BASE, SIM).graph.instance("ultrasonic_sensor").node
    assert isinstance(wall, SimWorld)
    assert phases(trace) == [Phase.READY, Phase.LEAVE_BASE, Phase.DRIVE_TO_TASK, Phase.CONTROLLED_STOP]
    [brake] = [r for r in trace if r.node == "emergency_brake" and r.outputs.brake]
    assert transition_tick(trace, Phase.CONTROLLED_STOP) == brake.k + 1  # the state machine saw the brake
    final = truths(trace)[-1]
    assert not any(r.outputs.health for r in trace if r.node == "ultrasonic_sensor")  # never hit
    assert abs(final.velocity[0]) < 0.01  # stopped
    assert 1.0 < wall.wall_x_m - final.position[0] < 5.0  # short of the wall, after crossing the threshold
    assert brake.outputs.brake[0].distance_in_meters < 5.0


def test_brake_latency_is_exactly_one_tick() -> None:
    # E-04 (docs/enhancements.md): in lockstep, sample to brake command is one hop, so one period h.
    trace = sim_trace()
    alarm = next(r for r in trace if r.node == "ultrasonic_sensor" and DistanceEvent.OBSTACLE_TOO_CLOSE in r.outputs.alarms)
    [brake] = [r for r in trace if r.node == "emergency_brake" and r.outputs.brake]
    [sample] = alarm.outputs.distance
    assert brake.k == alarm.k + 1
    assert brake.outputs.brake[0].header.stamp_ns - sample.header.stamp_ns == PERIOD


def test_leave_base_is_the_control_units_maneuver_then_authority_passes_to_the_mission_unit() -> None:
    trace = sim_trace(ticks=120)
    drive = transition_tick(trace, Phase.DRIVE_TO_TASK)
    planner = [r for r in trace if r.node == "planner" and r.outputs.guidance]
    assert planner and planner[0].k == drive + 1  # guidance only once the MU has authority
    at_handover = truths(trace)[drive]
    assert 3.0 < at_handover.position[0] < 4.0 and abs(at_handover.velocity[0]) < 0.06  # leave_distance_m, stopped
    statuses = [s for r in trace if r.node == "control_unit" for s in r.outputs.status]
    assert Maneuver(statuses[drive - 1].maneuver) is Maneuver.LEAVE_BASE and statuses[drive - 1].done


NO_BRAKE = {"emergency_brake": {"params": {"threshold_m": 0.0}}}
CRUISE = {"planner": {"kind": "guidance.cruise", "params": {}, "wiring": {"guidance": "guidance"}}}


def test_cruise_can_replace_the_planner() -> None:
    trace = sim_trace(override={"nodes": CRUISE})
    assert phases(trace) == [Phase.READY, Phase.LEAVE_BASE, Phase.DRIVE_TO_TASK, Phase.CONTROLLED_STOP]


def test_without_the_brake_cruise_hits_the_wall() -> None:
    trace = sim_trace(override={"nodes": NO_BRAKE | CRUISE})
    hits = [r for r in trace if r.node == "ultrasonic_sensor" and r.outputs.health]
    assert [h.outputs.health for h in hits] == [(HealthEvent.WALL_WAS_HIT,)]  # once


def test_without_the_brake_the_planner_slows_to_its_obstacle_margin() -> None:
    trace = sim_trace(override={"nodes": NO_BRAKE})
    final = truths(trace)[-1]
    assert not any(r.outputs.health for r in trace if r.node == "ultrasonic_sensor")
    assert Phase.CONTROLLED_STOP not in phases(trace)
    assert 1.0 < 25.0 - final.position[0] < 3.0  # about obstacle_margin_m = 2 (the CU lags a little)


# --- scenario 2 (battery_low.toml): battery low -> return to base ---------------------------------


def test_battery_low_case_returns_to_base() -> None:
    trace = sim_trace(ticks=300, overlays=(BATTERY,))
    assert phases(trace) == [Phase.READY, Phase.LEAVE_BASE, Phase.DRIVE_TO_TASK, Phase.RETURN_TO_BASE, Phase.IDLE_AT_BASE]
    turn = transition_tick(trace, Phase.RETURN_TO_BASE)
    charge = [b.charge for r in trace if r.node == "ultrasonic_sensor" for b in r.outputs.battery]
    assert charge[turn - 1] < 0.2 <= charge[turn - 2]  # read one tick later (Jacobi)
    assert not [r for r in trace if r.node == "emergency_brake" and r.outputs.brake]
    final = truths(trace)[-1]
    assert abs(final.position[0]) < 0.5 and abs(final.velocity[0]) < 0.05  # home, stopped
    [mission] = [r for r in trace if r.node == "mission"][-1].outputs.mission
    assert mission.health & 8  # HealthFlag.BATTERY_LOW, reported


# --- scenario 3 (override): a whole delivery, park and unload included -----------------------------

DELIVERY = {
    "nodes": {
        "ultrasonic_sensor": {"params": {"wall_x_m": 100.0}},
        "operator": {"params": {"script": "0.5 start_up; 1.0 task 12 0; 1.5 leave_base; 18.0 unload_done"}},
    }
}


def test_a_whole_delivery() -> None:
    trace = sim_trace(ticks=350, override=DELIVERY)
    assert phases(trace) == [
        Phase.READY, Phase.LEAVE_BASE, Phase.DRIVE_TO_TASK, Phase.PARK_AND_UNLOAD, Phase.RETURN_TO_BASE, Phase.IDLE_AT_BASE,
    ]  # fmt: skip
    park = transition_tick(trace, Phase.PARK_AND_UNLOAD)
    assert abs(truths(trace)[park].position[0] - 12.0) < 0.6
    progress = [m.progress for r in trace if r.node == "mission" and r.k == park - 1 for m in r.outputs.mission]
    assert progress[0] > 0.9
    assert abs(truths(trace)[-1].position[0]) < 0.5


# --- determinism ------------------------------------------------------------------------------------


@pytest.mark.parametrize("kind", ["iceoryx2", "iceoryx2-lockstep", "zmq"])
def test_sim_traces_are_identical_across_transports(kind: str) -> None:
    reference, other = sim_trace("memory"), sim_trace(kind)
    assert len(reference) == len(other) == 7 * 250
    for ra, rb in zip(reference, other):
        assert ra == rb, f"{kind} diverged at k={ra.k} node={ra.node}"


def test_sim_is_deterministic_and_the_seed_matters() -> None:
    a, b = sim_trace(override=seeds(3)), sim_trace(override=seeds(4))
    assert a == sim_trace(override=seeds(3))
    assert [r.outputs for r in a if r.node == "control_unit"] != [r.outputs for r in b if r.node == "control_unit"]


# --- the fake control unit --------------------------------------------------------------


FOLLOW = (ManeuverRequest(maneuver=Maneuver.FOLLOW_GUIDANCE),)


def test_control_unit_brake_overrides_guidance_and_latches() -> None:
    cu = FakeControlUnit()
    moving = State(velocity=(5.0, 0.0))  # gain * 5 m/s exceeds the brake limit
    engaged = BrakeCommand(engaged=True)
    follow = Memory(setpoint=(2.0, 0.0), maneuver=Maneuver.FOLLOW_GUIDANCE)
    mem, out = cu.step(follow, CuInputs((), (engaged,), FOLLOW, (moving,)), 0)
    assert mem.braking and out.actuation[0].acceleration[0] == -cu.brake_decel_mps2
    mem, out = cu.step(mem, CuInputs((), (), (), (moving,)), PERIOD)  # no new brake message: still braking
    assert mem.braking and out.actuation[0].acceleration[0] < 0


def test_control_unit_estimate_is_truth_plus_seeded_noise() -> None:
    truth = State(header=Header(stamp_ns=5), position=(3.0, 0.0))
    _, a = FakeControlUnit(seed=1).step(Memory(), CuInputs((), (), (), (truth,)), 7)
    _, b = FakeControlUnit(seed=1).step(Memory(), CuInputs((), (), (), (truth,)), 7)
    [est] = a.state
    assert a.state == b.state and est.header.stamp_ns == 5  # stamped with the truth's sample time
    assert est.position[0] != 3.0 and abs(est.position[0] - 3.0) < 0.5


# --- fakes stay outside larry ----------------------------------------------------------------


def test_fake_kinds_need_the_package_in_config() -> None:
    import fakes.nodes  # noqa: F401  (imported, yet the base config must still refuse fakes)

    with pytest.raises(ConfigError, match=r"unknown kind 'fake.control_unit' \(defined in fakes"):
        load(BASE, override={"nodes": {"emergency_brake": {"kind": "fake.control_unit"}}})


def test_node_packages_are_allowlisted() -> None:
    with pytest.raises(ConfigError, match=r"run\.node_packages: 'os' is not an allowed node package"):
        load(BASE, override={"run": {"node_packages": ["os"]}})


def test_larry_does_not_import_fakes() -> None:
    code = "import sys, larry.config, larry.run; larry.config.load(larry.run.DEFAULT_CONFIG); assert 'fakes' not in sys.modules"
    subprocess.run([sys.executable, "-c", code], check=True, cwd=ROOT)


def test_fake_prefix_is_reserved_for_fakes() -> None:
    with pytest.raises(ValueError, match="kinds start with 'fake.' exactly when defined in `fakes`"):
        register("fake.impostor")(EmergencyBrake)


# --- free-running, one process per node, iceoryx2 IPC -------------------------------------


@pytest.mark.skipif(os.environ.get("LARRY_SKIP_PROCESS_TESTS") == "1", reason="multi-process test disabled")
def test_free_running_processes_stop_before_the_wall(tmp_path: Path) -> None:
    # A wall 8 m after the base (brake threshold at 3 m): the run is short (real time).
    overlay = tmp_path / "near.toml"
    overlay.write_text("[nodes.ultrasonic_sensor.params]\nwall_x_m = 11.0\n")
    cmd = [sys.executable, "-m", "larry.run", "launch", "-O", str(SIM), "-O", str(overlay), "--seconds", "12", "--show", "ultrasonic_sensor", "--show", "emergency_brake"]
    result = subprocess.run(cmd, capture_output=True, text=True, cwd=ROOT, timeout=30)
    assert result.returncode == 0, result.stderr
    assert "emergency_brake    brake=[BrakeCommand(" in result.stdout
    assert "WALL_WAS_HIT" not in result.stdout
    positions = [float(x) for x in re.findall(r"truth=\[State\(header=Header\(stamp_ns=\d+\), position=\[([\d.]+),", result.stdout)]
    assert positions and 6.0 < positions[-1] < 10.0  # past the threshold, short of the wall
