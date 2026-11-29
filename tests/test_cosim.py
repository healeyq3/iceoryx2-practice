"""Step 6: lockstep across processes (larry.cosim, docs/lockstep.md §6).

The central claim: splitting the system across processes, with iceoryx2 inside
the mission unit and MAVLink over UDP between computers, gives the same trace,
bit for bit, as the single-process lockstep run of the same config.
"""

import os
import re
import signal
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest

from larry import trace
from larry.clock import NS_PER_S, ManualClock
from larry.config import Resolved, load
from larry.mavlink import dialect
from larry.mavlink.codec import LOCKSTEP, OPERATOR, encode, frame_bytes, pack
from larry.mavlink.translate import heartbeat
from larry.messages import MavlinkFrame
from larry.ports import StreamIn, StreamOut
from larry.run import with_links
from larry.runtime import TickRecord, run_lockstep
from larry.transports.memory import Bus
from larry.transports.tick import LockstepError, TickGate
from larry.transports.udp import LockstepUdpLink

ROOT = Path(__file__).resolve().parents[1]
CONFIGS = ROOT / "configs"
BASE, SIM, BATTERY, MAV = (CONFIGS / n for n in ("larry.toml", "sim.toml", "battery_low.toml", "sim_mavlink.toml"))
PERIOD = NS_PER_S // 10
VEHICLE = "ultrasonic_sensor,control_unit"  # the sim world and the fake control unit: one "computer"
MU = "mission,planner,obstacle_fusion"  # part of the mission unit in one process; the rest one process each

needs_processes = pytest.mark.skipif(os.environ.get("LARRY_SKIP_PROCESS_TESTS") == "1", reason="multi-process test disabled")


# --- the receiver's bookkeeping ----------------------------------------------------------


def test_gate_releases_each_tick_once_and_holds_back_later_ticks() -> None:
    gate: TickGate[str] = TickGate("svc")
    assert gate.complete and gate.release() == []  # tick 0 reads y^{-1}: nothing
    gate.data(0, "a")
    assert not gate.complete  # tick 1 needs the end of tick 0
    gate.end(0)
    gate.data(1, "b")  # the writer is already a tick ahead
    assert gate.complete and gate.release() == ["a"]
    gate.end(1)
    assert gate.release() == ["b"]


def test_gate_refuses_lost_markers_and_late_data() -> None:
    gate: TickGate[str] = TickGate("svc")
    gate.end(0)
    with pytest.raises(LockstepError, match="svc: data for tick 0 after its end-of-tick"):
        gate.data(0, "late")
    with pytest.raises(LockstepError, match="end-of-tick 2 follows end-of-tick 0; markers were lost"):
        gate.end(2)


# --- traces as text ------------------------------------------------------------------------


def sim_trace(overlays: tuple[Path, ...], ticks: int) -> tuple[Resolved, list[TickRecord]]:
    cfg = load(BASE, *overlays)
    make = with_links(cfg, Bus().transport, None)
    records: list[TickRecord] = []
    run_lockstep([(i, make(i.name)) for i in cfg.graph.instances], ManualClock(), PERIOD, ticks, on_tick=records.append)
    return cfg, records


def test_trace_lines_round_trip_exactly() -> None:
    cfg, records = sim_trace((MAV,), 40)
    decoded = [trace.decode(trace.encode(r), cfg.graph) for r in records]
    assert decoded == records
    assert trace.merge([decoded[1::2], decoded[::2]], cfg.graph) == records  # tick, then graph order
    assert trace.digest(decoded) == trace.digest(records)


# --- the UDP link with end-of-tick markers -------------------------------------------------------


def free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def test_lockstep_udp_link_brackets_ticks_and_restores_stamps() -> None:
    address = ("127.0.0.1", free_port())
    rx, tx = LockstepUdpLink({"up": address}, timeout_s=2.0), LockstepUdpLink({"up": address}, timeout_s=2.0)
    reader = rx.stream_reader(StreamIn(MavlinkFrame, depth=8, service="up"))
    writer = tx.stream_writer(StreamOut(MavlinkFrame, service="up"))
    _, frames = pack([heartbeat(dialect.MAV_TYPE_GCS)] * 2, OPERATOR, 0, 7 * PERIOD)
    assert reader.take() == ()  # tick 0
    for f in frames:
        writer.write(f)
    tx.end_tick()  # end of tick 0
    tx.end_tick()  # tick 1: no frames, still a marker
    got = reader.take()  # tick 1: the frames of tick 0, as written (stamp included)
    assert got == frames and got[0].header.stamp_ns == 7 * PERIOD
    assert reader.take() == ()  # tick 2: tick 1 had none


def test_lockstep_udp_link_detects_a_lost_frame_and_a_silent_writer() -> None:
    address = ("127.0.0.1", free_port())
    reader = LockstepUdpLink({"up": address}, timeout_s=0.2).stream_reader(StreamIn(MavlinkFrame, service="up"))
    reader.take()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.sendto(encode(dialect.MAVLink_larry_tick_message(0, 0, 1), LOCKSTEP, 0), address)  # 1 frame, 0 arrived
        with pytest.raises(LockstepError, match="tick 0 has 1 frames, 0 arrived"):
            reader.take()
    reader = LockstepUdpLink({"up": ("127.0.0.1", free_port())}, timeout_s=0.2).stream_reader(StreamIn(MavlinkFrame, service="up"))
    reader.take()
    with pytest.raises(TimeoutError, match="up: no LARRY_TICK 0 within 0.2 s"):
        reader.take()


def test_lockstep_udp_link_needs_one_stamp_per_tick() -> None:
    writer = LockstepUdpLink({"up": ("127.0.0.1", free_port())}).stream_writer(StreamOut(MavlinkFrame, service="up"))
    (_, (a,)), (_, (b,)) = pack([heartbeat(dialect.MAV_TYPE_GCS)], OPERATOR, 0, 1), pack([heartbeat(dialect.MAV_TYPE_GCS)], OPERATOR, 1, 2)
    writer.write(a)
    with pytest.raises(LockstepError, match="share one stamp"):
        writer.write(b)
    assert frame_bytes(a) != frame_bytes(b)


# --- the whole system across processes ------------------------------------------------------------


def link_ports(tmp_path: Path) -> Path:
    """An overlay that moves the links to free ports (several runs may share this host)."""
    overlay = tmp_path / "ports.toml"
    links = "\n".join(f'{n} = {{ udp = "127.0.0.1:{free_port()}" }}' for n in ("cu_uplink", "cu_downlink", "op_uplink", "op_downlink"))
    overlay.write_text(f'[overlay]\nrequires = ["{MAV}"]\n\n[links]\n{links}\n')
    return overlay


def cosim(overlays: tuple[Path, ...], ticks: int, *extra: str, timeout: float = 60) -> subprocess.CompletedProcess[str]:
    cmd = [sys.executable, "-m", "larry.run", "cosim", *(a for o in overlays for a in ("-O", str(o))), "--ticks", str(ticks), "--show", "none", *extra]
    return subprocess.run(cmd, capture_output=True, text=True, cwd=ROOT, timeout=timeout)


SCENARIOS = {
    "sim": ((SIM,), 250, ["--group", VEHICLE]),
    "battery_low": ((BATTERY,), 300, ["--group", VEHICLE, "--group", MU]),
    "sim_mavlink": ((MAV,), 250, ["--group", VEHICLE + ",cu_link", "--group", MU]),
    "sim_mavlink+battery_low": ((MAV, BATTERY), 300, ["--group", VEHICLE + ",cu_link"]),
}


@needs_processes
@pytest.mark.parametrize("scenario", SCENARIOS)
def test_cross_process_trace_equals_single_process_trace(scenario: str, tmp_path: Path) -> None:
    overlays, ticks, groups = SCENARIOS[scenario]
    if MAV in overlays:
        overlays = (link_ports(tmp_path), *overlays[1:])
    cfg, reference = sim_trace(overlays, ticks)
    result = cosim(overlays, ticks, *groups, "--trace", str(tmp_path / "trace.jsonl"))
    assert result.returncode == 0, result.stderr
    records = trace.read(tmp_path / "trace.jsonl", cfg.graph)
    assert len(records) == len(reference) == ticks * len(cfg.graph.instances)
    for a, b in zip(reference, records):
        assert a == b, f"diverged at k={a.k} node={a.node}"
    assert f"trace {trace.digest(reference)} ({len(reference)} records)" in result.stdout


@needs_processes
def test_every_node_in_its_own_process(tmp_path: Path) -> None:
    overlays = (link_ports(tmp_path),)
    cfg, reference = sim_trace(overlays, 120)
    result = cosim(overlays, 120)
    assert result.returncode == 0, result.stderr
    assert f"trace {trace.digest(reference)}" in result.stdout
    assert f"{len(cfg.graph.instances)} processes" in result.stdout


# --- failures: the runner reports, it never hangs ---------------------------------------------------


def members_of(runner_pid: int) -> list[int]:
    out = subprocess.run(["pgrep", "-f", f"--namespace larry-cosim-{runner_pid}-"], capture_output=True, text=True).stdout
    return [int(p) for p in out.split()]


@needs_processes
def test_a_process_that_dies_stops_the_run_with_its_name() -> None:
    cmd = [sys.executable, "-m", "larry.run", "cosim", "-O", str(SIM), "--ticks", "100000000", "--show", "none", "--timeout", "2"]
    runner = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, cwd=ROOT)
    try:
        victim: list[int] = []
        for _ in range(200):  # until the brake's process runs
            out = subprocess.run(["pgrep", "-f", f"member emergency_brake .*--namespace larry-cosim-{runner.pid}-"], capture_output=True, text=True)
            if victim := [int(p) for p in out.stdout.split()]:
                break
            time.sleep(0.05)
        assert victim, "the brake process never started"
        time.sleep(1.0)  # let it tick a while
        os.kill(victim[0], signal.SIGKILL)
        _, err = runner.communicate(timeout=20)
    finally:
        runner.kill()
    assert runner.returncode == 1
    assert re.search(r"cosim: at tick \d+: processes exited without reporting: \{'emergency_brake': -9\}", err), err
    assert not members_of(runner.pid)  # the runner stopped the others


@needs_processes
def test_a_process_that_never_reports_times_out() -> None:
    t0 = time.monotonic()
    result = cosim((SIM,), 10, "--external", "operator", "--start-timeout", "3", timeout=30)
    assert result.returncode == 1
    assert "start by hand: " in result.stdout and " member operator " in result.stdout
    assert "cosim: at start: no report within 3.0 s from ['operator']" in result.stderr
    assert time.monotonic() - t0 < 20
