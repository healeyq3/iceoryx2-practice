"""Steps 7 and 8: recording (larry.recording) and replay (larry.replay), docs/recording.md.

The central claims: a recording holds exactly what every node read and wrote at
every tick, in every mode; replaying the recorded inputs into the unchanged node
code gives the recorded outputs bit for bit, for lockstep, cosim, and
free-running iceoryx2 runs alike; and a changed parameter shows where it first
makes a difference.
"""

import os
import re
import socket
import subprocess
import sys
from pathlib import Path

import pytest

from larry import messages, recording
from larry.clock import ManualClock
from larry.config import Resolved, apply, load
from larry.recording import Recorder, RecordingError
from larry.replay import replay_node, replay_nodes, replay_subgraph
from larry.run import override, with_links
from larry.runtime import TickRecord, run_lockstep
from larry.transports.memory import Bus

ROOT = Path(__file__).resolve().parents[1]
CONFIGS = ROOT / "configs"
BASE, SIM, MAV = (CONFIGS / n for n in ("larry.toml", "sim.toml", "sim_mavlink.toml"))
MU = ["mission", "planner", "obstacle_fusion", "emergency_brake"]  # the mission unit's logic: live in a subgraph replay
BRIDGES = ["cu_bridge", "operator_bridge"]
BRAKE_4M = {"nodes": {"emergency_brake": {"params": {"threshold_m": 4.0}}}}

needs_processes = pytest.mark.skipif(os.environ.get("LARRY_SKIP_PROCESS_TESTS") == "1", reason="multi-process test disabled")


def record_lockstep(cfg: Resolved, ticks: int, path: Path, run_id: str = "test") -> list[TickRecord]:
    """A lockstep run, recorded: the reference records, and the file at `path`."""
    make = with_links(cfg, Bus().transport, None)
    records: list[TickRecord] = []
    names = [i.name for i in cfg.graph.instances]
    with Recorder(path, cfg, names, run_id=run_id, unit="lockstep", mode="lockstep", clock="manual", drop=False) as rec:

        def both(r: TickRecord) -> None:
            records.append(r)
            rec(r)

        run_lockstep([(i, make(i.name)) for i in cfg.graph.instances], ManualClock(), cfg.run.period_ns, ticks, on_tick=both)
    return records


@pytest.fixture(scope="module")
def mav(tmp_path_factory: pytest.TempPathFactory) -> tuple[recording.Recording, list[TickRecord]]:
    """sim_mavlink.toml, 250 ticks, recorded: the brake fires at k = 190."""
    path = tmp_path_factory.mktemp("mav") / "lockstep.mcap"
    reference = record_lockstep(load(BASE, MAV), 250, path)
    return recording.read([path]), reference


# --- recording -------------------------------------------------------------------------------


def test_a_recording_holds_exactly_the_tick_records(mav: tuple[recording.Recording, list[TickRecord]]) -> None:
    rec, reference = mav
    assert rec.cfg.hash == load(BASE, MAV).hash
    for name in rec.nodes:
        assert list(rec.records[name]) == [r for r in reference if r.node == name]  # inputs and outputs, bit for bit
    [unit] = rec.units
    assert (unit.mode, unit.clock, unit.records, dict(unit.dropped)) == ("lockstep", "manual", len(reference), {})


def test_a_killed_process_leaves_a_usable_prefix(tmp_path: Path) -> None:
    path = tmp_path / "lockstep.mcap"
    reference = record_lockstep(load(BASE, SIM), 200, path)
    data = path.read_bytes()
    _ = (tmp_path / "cut").mkdir()
    (tmp_path / "cut" / "lockstep.mcap").write_bytes(data[: len(data) * 2 // 3])  # no footer, half a chunk
    rec = recording.read([tmp_path / "cut"])
    assert rec.units[0].records == -1  # not closed
    for name in rec.nodes:
        got = rec.records[name]
        assert 0 < len(got) < 200 and list(got) == [r for r in reference if r.node == name][: len(got)]
    assert replay_nodes(rec) == dict.fromkeys(rec.nodes)


def test_schema_drift_is_rejected(mav: tuple[recording.Recording, list[TickRecord]], tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    path = tmp_path / "lockstep.mcap"
    _ = record_lockstep(load(BASE, SIM), 3, path)
    # The IDL changed a type (here: only its canonical text; the hash check comes first, below).
    monkeypatch.setitem(messages.SCHEMAS, "larry::Distance", messages.SCHEMAS["larry::Distance"].replace("float some_other_property", "float x"))
    with pytest.raises(RecordingError, match=r"schema drift: the recording has larry::Distance"):
        _ = recording.read([path])
    monkeypatch.undo()
    monkeypatch.setattr(messages.Distance, "SCHEMA_HASH", "0000000000000000")
    with pytest.raises(RecordingError, match="config or schema drift: .*message schemas differ"):
        _ = recording.read([path])


def test_files_of_two_runs_are_rejected(tmp_path: Path) -> None:
    cfg = load(BASE, SIM)
    _ = record_lockstep(cfg, 3, tmp_path / "a.mcap", run_id="one")
    _ = record_lockstep(cfg, 3, tmp_path / "b.mcap", run_id="two")
    with pytest.raises(RecordingError, match="files of more than one run"):
        _ = recording.read([tmp_path])


# --- replay: bit for bit -------------------------------------------------------------------------


def test_every_node_replays_bit_for_bit(mav: tuple[recording.Recording, list[TickRecord]]) -> None:
    rec, _ = mav
    assert replay_nodes(rec) == dict.fromkeys(rec.nodes)
    brake = rec.cfg.graph.instance("emergency_brake").node
    assert list(replay_node(brake, rec.records["emergency_brake"])) == list(rec.records["emergency_brake"])


def test_the_mission_unit_replays_live_against_recorded_bridges_and_world(mav: tuple[recording.Recording, list[TickRecord]]) -> None:
    rec, _ = mav
    records, divergences = replay_subgraph(rec, MU)
    assert divergences == dict.fromkeys(MU)
    assert len(records) == 250 * len(MU)
    _, divergences = replay_subgraph(rec, MU + BRIDGES)  # the bridges live too: the links on the bus, seeded loss
    assert divergences == dict.fromkeys(MU + BRIDGES)


def test_another_config_needs_an_explicit_what_if(mav: tuple[recording.Recording, list[TickRecord]]) -> None:
    rec, _ = mav
    other = apply(rec.cfg.data, (), BRAKE_4M)
    with pytest.raises(RecordingError, match="is not the recorded config"):
        _ = replay_nodes(rec, other)
    rewired = apply(rec.cfg.data, (), {"nodes": {"planner": {"kind": "guidance.cruise", "params": {}, "wiring": {"guidance": "guidance"}}}})
    with pytest.raises(RecordingError, match="planner: the config changes its ports"):
        _ = replay_nodes(rec, rewired, ["planner"], what_if=True)


# --- replay: what-if ---------------------------------------------------------------------------------


def test_what_if_reports_the_first_divergence(mav: tuple[recording.Recording, list[TickRecord]]) -> None:
    rec, _ = mav
    cfg = apply(rec.cfg.data, (), override(["nodes.emergency_brake.params.threshold_m=4.0"]))
    alone = replay_nodes(rec, cfg, what_if=True)
    d = alone["emergency_brake"]
    assert d is not None and (d.k, d.port, len(d.recorded), d.replayed) == (190, "out.brake", 1, ())
    assert all(v is None for n, v in alone.items() if n != "emergency_brake")  # open loop: nothing else changes
    _, live = replay_subgraph(rec, MU, cfg, what_if=True)
    first = {n: (v.k, v.port) for n, v in live.items() if v is not None}
    assert first == {"emergency_brake": (190, "out.brake"), "mission": (191, "in.brake"), "planner": (192, "in.mission")}


# --- across processes, and free-running ----------------------------------------------------------------


def free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def link_ports(tmp_path: Path) -> Path:
    """sim_mavlink.toml with its links on free ports (several runs may share this host)."""
    overlay = tmp_path / "ports.toml"
    links = "\n".join(f'{n} = {{ udp = "127.0.0.1:{free_port()}" }}' for n in ("cu_uplink", "cu_downlink", "op_uplink", "op_downlink"))
    overlay.write_text(f'[overlay]\nrequires = ["{MAV}"]\n\n[links]\n{links}\n')
    return overlay


def larry_run(*args: str, timeout: float = 90) -> subprocess.CompletedProcess[str]:
    result = subprocess.run([sys.executable, "-m", "larry.run", *args], capture_output=True, text=True, cwd=ROOT, timeout=timeout)
    assert result.returncode == 0, result.stderr
    return result


@needs_processes
def test_a_cosim_recording_equals_the_lockstep_recording(mav: tuple[recording.Recording, list[TickRecord]], tmp_path: Path) -> None:
    ports = link_ports(tmp_path)
    _ = larry_run("cosim", "-O", str(ports), "--ticks", "120", "--show", "none", "--group", "ultrasonic_sensor,control_unit,cu_link", "--record", str(tmp_path / "rec"))
    rec, reference = recording.read([tmp_path / "rec"]), mav[1]
    assert len(rec.units) == 8 and {u.mode for u in rec.units} == {"cosim"}
    for name in rec.nodes:
        assert list(rec.records[name]) == [r for r in reference if r.node == name][:120]
    _, divergences = replay_subgraph(rec, MU + BRIDGES)
    assert divergences == dict.fromkeys(MU + BRIDGES)


@needs_processes
def test_a_free_running_iceoryx2_recording_replays_bit_for_bit(tmp_path: Path) -> None:
    out = larry_run("launch", "-O", str(SIM), "--seconds", "4", "--show", "none", "--group", ",".join(MU), "--record", str(tmp_path / "rec"))
    assert out.stdout.count("recorded ") == 4  # the group, the sim world, the control unit, the operator
    rec = recording.read([tmp_path / "rec"])
    assert {u.clock for u in rec.units} == {"monotonic"} and not rec.cut
    assert all(len(rec.records[n]) > 20 for n in rec.nodes)
    assert replay_nodes(rec) == dict.fromkeys(rec.nodes)
    _, divergences = replay_subgraph(rec, MU)  # one group process: one tick sequence
    assert divergences == dict.fromkeys(MU)
    with pytest.raises(RecordingError, match="different tick times"):
        _ = replay_subgraph(rec, ["mission", "control_unit"])  # two processes, two clocks


@needs_processes
def test_record_and_replay_from_the_command_line(tmp_path: Path) -> None:
    _ = larry_run("lockstep", "-O", str(SIM), "--ticks", "250", "--show", "none", "--record", str(tmp_path / "rec"))
    out = larry_run("replay", str(tmp_path / "rec"), "--live", ",".join(MU), "--set", "nodes.emergency_brake.params.threshold_m=4.0").stdout
    assert "(what-if; recorded " in out
    assert re.search(r"emergency_brake +differs first at k=\d+ t=[\d.]+s out\.brake: recorded \[BrakeCommand\(.*\)\] replayed \[\]", out), out
    assert "obstacle_fusion      bit-for-bit equal" in out
    again = subprocess.run([sys.executable, "-m", "larry.run", "lockstep", "-O", str(SIM), "--ticks", "1", "--record", str(tmp_path / "rec")], capture_output=True, text=True, cwd=ROOT)
    assert again.returncode != 0  # never overwrite a recording
