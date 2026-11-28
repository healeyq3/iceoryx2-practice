"""Step 4a: the sim world and the fake control unit close the loop (configs/sim.toml)."""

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
from larry.messages import BrakeCommand, Header, HealthEvent, State
from larry.nodes.emergency_brake import EmergencyBrake
from larry.registry import register
from larry.runtime import TickRecord, run_lockstep
from larry.transports.iox import IoxTransport
from larry.transports.memory import Bus
from larry.transports.zeromq import Network

ROOT = Path(__file__).resolve().parents[1]
BASE, SIM = ROOT / "configs" / "larry.toml", ROOT / "configs" / "sim.toml"
PERIOD = NS_PER_S // 10
_unique = itertools.count()


def transports(kind: str) -> Any:
    if kind == "memory":
        return Bus().transport
    if kind == "zmq":
        return Network(lockstep=True).transport
    return lambda name: IoxTransport(f"{name}_sim_{next(_unique)}", iox2.ServiceType.Local)


def sim_trace(kind: str = "memory", ticks: int = 120, override: dict[str, Any] | None = None) -> list[TickRecord]:
    make = transports(kind)
    instances = load(BASE, SIM, override=override).graph.instances
    trace: list[TickRecord] = []
    run_lockstep([(i, make(i.name)) for i in instances], ManualClock(), PERIOD, ticks, on_tick=trace.append)
    return trace


def truths(trace: list[TickRecord]) -> list[State]:
    return [s for r in trace if r.node == "ultrasonic_sensor" for s in r.outputs.truth]


def seeds(seed: int) -> dict[str, Any]:
    return {"nodes": {"ultrasonic_sensor": {"params": {"seed": seed}}, "control_unit": {"params": {"seed": seed}}}}


# --- the demo: Larry stops short of the wall ----------------------------------------


def test_sim_brakes_and_stops_before_the_wall() -> None:
    trace = sim_trace()
    wall = load(BASE, SIM).graph.instance("ultrasonic_sensor").node
    assert isinstance(wall, SimWorld)
    [brake] = [r for r in trace if r.node == "emergency_brake" and r.outputs.brake]
    final = truths(trace)[-1]
    assert not any(r.outputs.health for r in trace if r.node == "ultrasonic_sensor")  # never hit
    assert abs(final.velocity[0]) < 0.01  # stopped
    assert 1.0 < wall.wall_x_m - final.position[0] < 5.0  # short of the wall, after crossing the threshold
    assert brake.outputs.brake[0].distance_in_meters < 5.0


def test_without_the_brake_larry_hits_the_wall() -> None:
    trace = sim_trace(override={"nodes": {"emergency_brake": {"params": {"threshold_m": 0.0}}}})
    hits = [r for r in trace if r.node == "ultrasonic_sensor" and r.outputs.health]
    assert [h.outputs.health for h in hits] == [(HealthEvent.WALL_WAS_HIT,)]  # once


@pytest.mark.parametrize("kind", ["iceoryx2", "zmq"])
def test_sim_traces_are_identical_across_transports(kind: str) -> None:
    reference, other = sim_trace("memory"), sim_trace(kind)
    assert len(reference) == len(other) == 4 * 120
    for ra, rb in zip(reference, other):
        assert ra == rb, f"{kind} diverged at k={ra.k} node={ra.node}"


def test_sim_is_deterministic_and_the_seed_matters() -> None:
    a, b = sim_trace(override=seeds(3)), sim_trace(override=seeds(4))
    assert a == sim_trace(override=seeds(3))
    assert [r.outputs for r in a if r.node == "control_unit"] != [r.outputs for r in b if r.node == "control_unit"]


# --- the fake control unit --------------------------------------------------------------


def test_control_unit_brake_overrides_guidance_and_latches() -> None:
    cu = FakeControlUnit()
    moving = State(velocity=(5.0, 0.0))  # gain * 5 m/s exceeds the brake limit
    engaged = BrakeCommand(engaged=True)
    mem, out = cu.step(Memory(setpoint=(2.0, 0.0)), CuInputs((), (engaged,), (moving,)), 0)
    assert mem.braking and out.actuation[0].acceleration[0] == -cu.brake_decel_mps2
    mem, out = cu.step(mem, CuInputs((), (), (moving,)), PERIOD)  # no new brake message: still braking
    assert mem.braking and out.actuation[0].acceleration[0] < 0


def test_control_unit_estimate_is_truth_plus_seeded_noise() -> None:
    truth = State(header=Header(stamp_ns=5), position=(3.0, 0.0))
    _, a = FakeControlUnit(seed=1).step(Memory(), CuInputs((), (), (truth,)), 7)
    _, b = FakeControlUnit(seed=1).step(Memory(), CuInputs((), (), (truth,)), 7)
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
    # Start 4 m from the threshold so the run is short (real time).
    overlay = tmp_path / "near.toml"
    overlay.write_text("[nodes.ultrasonic_sensor.params]\nstart_x_m = 12.0\n")
    cmd = [sys.executable, "-m", "larry.run", "launch", "-O", str(SIM), "-O", str(overlay), "--seconds", "5", "--show", "ultrasonic_sensor", "--show", "emergency_brake"]
    result = subprocess.run(cmd, capture_output=True, text=True, cwd=ROOT, timeout=30)
    assert result.returncode == 0, result.stderr
    assert "emergency_brake    brake=[BrakeCommand(" in result.stdout
    assert "WALL_WAS_HIT" not in result.stdout
    positions = [float(x) for x in re.findall(r"truth=\[State\(header=Header\(stamp_ns=\d+\), position=\[([\d.]+),", result.stdout)]
    assert positions and 15.0 < positions[-1] < 19.0  # past the threshold, short of the wall
