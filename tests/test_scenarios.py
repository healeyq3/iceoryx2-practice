"""The whole system in sim: Larry's scenarios (docs/about-larry.md §2, §5).

configs/larry.toml (the mission unit) + configs/sim.toml (the world, the fake
control unit, the fake operator, the MAVLink link models), with overlays.
"""

import os
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

from larry.core.clock import NS_PER_S
from larry.system.config import Resolved, load
from larry.runtime.runner import StepRecord
from larry.messages import Alarm, Phase
from larry.runtime.sim import local

ROOT = Path(__file__).resolve().parent.parent
CONFIGS = ROOT / "configs"


def config(overlay: str = "sim") -> Resolved:
    return load(CONFIGS / "larry.toml", CONFIGS / f"{overlay}.toml")


def run(cfg: Resolved, until_s: float) -> list[StepRecord]:
    steps: list[StepRecord] = []
    local(cfg.graph, on_step=steps.append).run_until(round(until_s * NS_PER_S))
    return steps


def phases(steps: list[StepRecord]) -> list[Phase]:
    out: list[Phase] = []
    for r in steps:
        if r.node == "mission" and r.outputs.mission is not None:
            p = Phase(r.outputs.mission.phase)
            if not out or out[-1] is not p:
                out.append(p)
    return out


def test_a_whole_delivery() -> None:
    steps = run(config(), 80)
    assert phases(steps) == [
        Phase.IDLE_AT_BASE, Phase.READY, Phase.LEAVE_BASE, Phase.DRIVE_TO_TASK,
        Phase.PARK_AND_UNLOAD, Phase.RETURN_TO_BASE, Phase.IDLE_AT_BASE,
    ]  # fmt: skip
    truth = [r.outputs.truth for r in steps if r.node == "sim_world" and r.outputs.truth is not None]
    assert max(s.position[0] for s in truth) > 39.0  # it got to the task at x = 40
    assert abs(truth[-1].position[0]) < 0.5  # and back to the base


def test_an_obstacle_stops_larry_before_the_wall() -> None:
    steps = run(config("obstacle"), 40)
    assert phases(steps)[-1] is Phase.CONTROLLED_STOP
    alarms = [a for r in steps if r.node == "emergency_brake" for a in r.outputs.alarms]
    assert alarms == [Alarm.OBSTACLE_TOO_CLOSE]
    truth = [r.outputs.truth for r in steps if r.node == "sim_world" and r.outputs.truth is not None]
    assert max(s.position[0] for s in truth) < 25.0  # the wall
    assert abs(truth[-1].velocity[0]) < 0.05  # stopped


def test_the_brake_reacts_at_the_samples_own_time() -> None:
    """R-N-02: zero logical delay from the sample to the brake command (and to the control unit's link)."""
    steps = run(config("obstacle"), 40)
    brake = next(r for r in steps if r.node == "emergency_brake" and r.outputs.brake)
    sample = brake.inputs.distance[-1]
    assert brake.act.t_ns == sample.header.stamp_ns
    bridge = next(r for r in steps if r.node == "cu_bridge" and r.inputs.brake)
    assert bridge.act.t_ns == brake.act.t_ns


def test_battery_low_returns_to_base() -> None:
    steps = run(config("battery_low"), 60)
    assert phases(steps)[-3:] == [Phase.DRIVE_TO_TASK, Phase.RETURN_TO_BASE, Phase.IDLE_AT_BASE]


def test_the_lossy_operator_link_still_gets_every_command_judged_once() -> None:
    steps = run(config(), 80)
    verdicts = [v.response.command_id for r in steps if r.node == "mission" for v in r.outputs.verdicts]
    assert sorted(verdicts) == [1, 2, 3, 4]  # start_up, task, leave_base, unload_done: each once
    lost = [r for r in steps if r.node in ("operator_up", "operator_down") and len(r.outputs.rx) < len(r.inputs.tx)]
    assert lost  # frames were lost on the way, and the retries covered it


def test_sim_runs_are_deterministic() -> None:
    def digest(steps: list[StepRecord]) -> list[str]:
        return [f"{r.node} {r.act!r} {r.outputs!r}" for r in steps]

    assert digest(run(config(), 20)) == digest(run(config(), 20))


def test_across_processes_equals_in_process(tmp_path: Path) -> None:
    until = 15.0
    result = subprocess.run(
        [sys.executable, "-m", "larry.cli", "sim", str(CONFIGS / "larry.toml"), "-O", str(CONFIGS / "sim.toml"),
         "--until", str(until), "--trace-dir", str(tmp_path)],
        cwd=tmp_path, env=dict(os.environ), capture_output=True, text=True, timeout=300, check=False,
    )  # fmt: skip
    assert result.returncode == 0, result.stdout + result.stderr
    expected: dict[str, list[str]] = defaultdict(list)
    for r in run(config(), until):
        expected[r.node].append(f"{r.act!r} | {r.inputs!r} | {r.outputs!r}")
    for node, lines in expected.items():
        assert (tmp_path / f"{node}.trace").read_text().splitlines() == lines, node
