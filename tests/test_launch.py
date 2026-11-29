"""Across processes: one process per node, iceoryx2 between them (larry.runtime.launch).

sim: the conductor drives the node processes; every node's step records
must equal the in-process run, line for line.
real: the same graph on real clocks; the brake still engages.
"""

import os
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

from larry.system.config import load
from larry.runtime.runner import StepRecord
from larry.runtime.sim import local

TESTS = Path(__file__).resolve().parent
CONFIG = TESTS / "configs" / "toys.toml"
ENV = {**os.environ, "PYTHONPATH": str(TESTS)}


def launch(*args: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, "-m", "larry.cli", *args, str(CONFIG), "--import=toys"],
        env=ENV, capture_output=True, text=True, timeout=120, check=False,
    )


def test_sim_across_processes_equals_in_process(tmp_path: Path) -> None:
    import toys  # noqa: F401  # pyright: ignore[reportUnusedImport]  # registers test.* kinds here too

    result = launch("sim", "--until", "1.0", "--trace-dir", str(tmp_path))
    assert result.returncode == 0, result.stdout + result.stderr

    expected: dict[str, list[str]] = defaultdict(list)

    def record(r: StepRecord) -> None:
        expected[r.node].append(f"{r.act!r} | {r.inputs!r} | {r.outputs!r}")

    local(load(CONFIG).graph, on_step=record).run_until(1_000_000_000)
    assert set(expected) == {p.stem for p in tmp_path.glob("*.trace")}
    for node, lines in expected.items():
        assert (tmp_path / f"{node}.trace").read_text().splitlines() == lines, node


def test_real_time_runs_and_the_brake_engages() -> None:
    result = launch("real", "--duration", "1.5", "--show", "brake")
    out = result.stdout + result.stderr
    assert result.returncode == 0, out
    assert "engaged=True" in out, out
    assert "brake: " in out and "steps" in out, out  # every node reports its stats at shutdown
