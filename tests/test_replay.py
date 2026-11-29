"""Recording and replay (R-N-05): a replay reproduces every node's outputs exactly."""

import subprocess
import sys
from pathlib import Path

import pytest

from larry.core.clock import NS_PER_S
from larry.system.config import ConfigError, load
from larry.runtime.runner import each_step
from larry.runtime.launch import local_recorder
from larry.record.recording import Recording
from larry.record.replay import replay
from larry.runtime.sim import local

CONFIGS = Path(__file__).resolve().parent.parent / "configs"


def record_sim(directory: Path, overlay: str, until_s: float) -> list[Recording]:
    cfg = load(CONFIGS / "larry.toml", CONFIGS / f"{overlay}.toml")
    local(cfg.graph, on_step=each_step([local_recorder(cfg, directory)])).run_until(round(until_s * NS_PER_S))
    return [Recording(p) for p in sorted(directory.glob("*.rec"))]


def test_every_node_of_a_sim_run_replays_exactly(tmp_path: Path) -> None:
    recordings = record_sim(tmp_path, "sim", 30)
    assert len(recordings) == 15  # every node; every port kind is in this graph
    for rec in recordings:
        result = replay(rec)
        assert result.first_difference is None, (rec.node, result.first_difference)
        assert result.steps == len(rec.steps) > 0


def test_a_real_time_run_replays_exactly(tmp_path: Path) -> None:
    """Real time is not deterministic; its record is, so replay is exact."""
    run = subprocess.run(
        [sys.executable, "-m", "larry.cli", "real", str(CONFIGS / "larry.toml"), "-O", str(CONFIGS / "sim.toml"),
         "--duration", "3", "--record", str(tmp_path)],
        cwd=tmp_path, capture_output=True, text=True, timeout=120, check=False,
    )  # fmt: skip
    assert run.returncode == 0, run.stdout + run.stderr
    check = subprocess.run([sys.executable, "-m", "larry.cli", "replay", str(tmp_path)], capture_output=True, text=True, check=False)
    assert check.returncode == 0, check.stdout + check.stderr
    assert check.stdout.count("identical") == 15, check.stdout


def test_what_if_names_the_first_difference(tmp_path: Path) -> None:
    recordings = {r.node: r for r in record_sim(tmp_path, "obstacle", 30)}
    brake = recordings["emergency_brake"]
    assert replay(brake).first_difference is None
    diff = replay(brake, {"threshold_m": 8.0}).first_difference
    assert diff is not None and diff.port == "brake"  # it brakes earlier: at 8 m, not 5 m
    assert "engaged=True" in diff.replayed and diff.recorded == "()"


def test_replay_refuses_a_recording_whose_message_layouts_changed(tmp_path: Path) -> None:
    rec = next(r for r in record_sim(tmp_path, "sim", 1) if r.node == "emergency_brake")
    rec.schema_hashes["larry::Distance"] = "0000000000000000"  # as if Distance had a new field
    with pytest.raises(ConfigError, match=r"layouts changed.*larry::Distance"):
        _ = replay(rec)
