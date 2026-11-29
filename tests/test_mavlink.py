"""Step 4b: MAVLink dialect, translation, reliability, links, and the bridges."""

import itertools
import math
import os
import re
import socket
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any, final, override

import iceoryx2 as iox2
import pytest
from pymavlink.dialects.v20 import common

from fakes.nodes.cu_link import ControlUnitLink, LinkState
from fakes.nodes.cu_link import Inputs as LinkInputs
from fakes.operator import parse_order, parse_script
from larry.clock import NS_PER_S, ManualClock, Time
from larry.config import ConfigError, load
from larry.graph import Instance
from larry.mavlink import dialect
from larry.mavlink.codec import MISSION_UNIT, OPERATOR, decode, encode, from_ms, frame_bytes, pack, to_frame, to_ms, unpack
from larry.mavlink.reliable import Inbox, Outbox
from larry.mavlink.translate import (
    NO_PARAMS,
    CommandAck,
    CommandLong,
    LarryStatus,
    ack,
    brake_from_mavlink,
    brake_params,
    command_id,
    command_long,
    guidance_from_mavlink,
    guidance_to_mavlink,
    heartbeat,
    operator_from_mavlink,
    operator_params,
    state_from_mavlink,
    state_to_mavlink,
)
from larry.messages import (
    BrakeCommand,
    CommandResult,
    Distance,
    Guidance,
    Header,
    Maneuver,
    MavlinkFrame,
    OperatorCommand,
    OperatorCommandKind,
    Phase,
    State,
)
from larry.node import AbstractNode
from larry.nodes.cu_bridge import BridgeState, ControlUnitBridge
from larry.nodes.cu_bridge import Inputs as BridgeInputs
from larry.nodes.cu_bridge import Outputs as BridgeOutputs
from larry.ports import EventIn, StreamIn, StreamOut
from larry.run import lockstep_transports, with_links
from larry.runtime import TickRecord, run_lockstep
from larry.transports.iox import IoxTransport
from larry.transports.link import Loss, Lossy
from larry.transports.memory import Bus
from larry.transports.udp import UdpLink

ROOT = Path(__file__).resolve().parents[1]
BASE, MAV = ROOT / "configs" / "larry.toml", ROOT / "configs" / "sim_mavlink.toml"
BATTERY = ROOT / "configs" / "battery_low.toml"
PERIOD = NS_PER_S // 10
T = 1_000 * NS_PER_S  # some tick time, whole milliseconds
_unique = itertools.count()


# --- the dialect -----------------------------------------------------------------------


def test_generated_dialect_is_fresh() -> None:
    result = subprocess.run([sys.executable, "-m", "larry.mavlink.gen", "--check"], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr


COPIED = ["HEARTBEAT", "COMMAND_LONG", "COMMAND_ACK", "LOCAL_POSITION_NED", "SET_POSITION_TARGET_LOCAL_NED"]


@pytest.mark.parametrize("name", COPIED)
def test_copied_messages_are_wire_identical_to_common(name: str) -> None:
    ours, theirs = (getattr(m, f"MAVLink_{name.lower()}_message") for m in (dialect, common))
    assert (ours.id, ours.crc_extra, ours.fieldnames, ours.fieldtypes, ours.unpacker.format) == (
        theirs.id, theirs.crc_extra, theirs.fieldnames, theirs.fieldtypes, theirs.unpacker.format,
    )  # fmt: skip


def test_common_peer_decodes_our_frames() -> None:
    data = encode(command_long(dialect.LARRY_CMD_TASK, 7, NO_PARAMS, 0, MISSION_UNIT), OPERATOR, 0)
    msg = common.MAVLink(None).decode(bytearray(data))
    assert isinstance(msg, common.MAVLink_command_long_message)
    assert (msg.command, msg.param1) == (dialect.LARRY_CMD_TASK, 7.0)


def test_larry_ids_are_free_in_pymavlink_all() -> None:
    from pymavlink.dialects.v20 import all as everything

    assert dialect.MAVLink_larry_status_message.id not in everything.mavlink_map
    assert dialect.MAVLink_larry_cu_status_message.id not in everything.mavlink_map
    assert dialect.MAVLink_larry_tick_message.id not in everything.mavlink_map
    ours = {v for k, v in vars(dialect).items() if k.startswith("LARRY_CMD_")}
    assert not ours & set(everything.enums["MAV_CMD"])


# --- codec ---------------------------------------------------------------------------------


def test_frames_round_trip_and_bad_frames_are_dropped() -> None:
    seq, frames = pack([heartbeat(dialect.MAV_TYPE_GCS), heartbeat(dialect.MAV_TYPE_GCS)], OPERATOR, 255, T)
    assert seq == 1  # wraps at 256
    assert [m.get_seq() for m in unpack(frames)] == [255, 0]
    good = frame_bytes(frames[0])
    corrupt = bytearray(good)
    corrupt[-1] ^= 0xFF
    assert decode(bytes(corrupt)) is None and decode(good[:-3]) is None and decode(b"") is None
    assert unpack((to_frame(bytes(corrupt), T), frames[1])) == unpack(frames[1:])


@pytest.mark.parametrize("stamp", [0, T, 2**32 * 1_000_000 * 3 + 5 * 1_000_000])  # incl. after 3 uint32 wraps
def test_time_boot_ms_unwraps_near_the_receiver(stamp: Time) -> None:
    for receiver in (stamp, stamp + 5 * NS_PER_S, max(0, stamp - 5 * NS_PER_S)):
        assert from_ms(to_ms(stamp), receiver) == stamp


# --- translation round trips ------------------------------------------------------------------


def through_wire(msg: Any) -> Any:
    out = decode(encode(msg, MISSION_UNIT, 0))
    assert out is not None
    return out


def test_guidance_round_trip() -> None:
    g = Guidance(header=Header(stamp_ns=T), velocity=(2.0, -0.5))
    assert guidance_from_mavlink(through_wire(guidance_to_mavlink(g, OPERATOR)), T) == g


def test_guidance_that_is_not_a_velocity_setpoint_is_rejected() -> None:
    m = guidance_to_mavlink(Guidance(), OPERATOR)
    m.type_mask = 0  # a position + velocity + acceleration target
    assert guidance_from_mavlink(through_wire(m), T) is None


def test_state_round_trip() -> None:
    s = State(header=Header(stamp_ns=T), position=(12.25, -1.5), velocity=(1.75, 0.25))
    assert state_from_mavlink(through_wire(state_to_mavlink(s)), T) == s


def test_brake_round_trip() -> None:
    b = BrakeCommand(header=Header(stamp_ns=T), engaged=True, distance_in_meters=4.5)
    m = through_wire(command_long(*brake_params(b)[:1], 9, brake_params(b)[1], 0, MISSION_UNIT))
    assert brake_from_mavlink(m, T) == b and command_id(m) == 9


@pytest.mark.parametrize("kind", list(OperatorCommandKind))
def test_operator_command_round_trip(kind: OperatorCommandKind) -> None:
    target = (30.0, -2.5) if kind is OperatorCommandKind.TASK else (0.0, 0.0)
    c = OperatorCommand(header=Header(stamp_ns=T), command_id=12345, kind=kind, target=target)
    command, params = operator_params(c)
    m = through_wire(command_long(command, c.command_id, params, 0, MISSION_UNIT))
    assert operator_from_mavlink(m, T) == c


def test_ack_echoes_the_command_id_to_the_sender() -> None:
    cmd = decode(encode(command_long(dialect.LARRY_CMD_ABORT, 2**24 - 1, NO_PARAMS, 3, MISSION_UNIT), OPERATOR, 0))
    assert isinstance(cmd, CommandLong)
    a = through_wire(ack(cmd, dialect.MAV_RESULT_ACCEPTED))
    got = (command_id(a), a.command, a.target_system, a.target_component)
    assert got == (2**24 - 1, dialect.LARRY_CMD_ABORT, OPERATOR.system, OPERATOR.component)


# --- reliability ---------------------------------------------------------------------------------


def test_outbox_retries_until_acked() -> None:
    retry = NS_PER_S // 2
    box, cid = Outbox().submit(dialect.LARRY_CMD_START_UP, NO_PARAMS, 0)
    box, sent = box.due(0, retry, MISSION_UNIT)
    assert [(command_id(m), m.confirmation) for m in sent] == [(cid, 0)]
    assert box.due(retry - 1, retry, MISSION_UNIT)[1] == []  # not yet
    box, sent = box.due(retry, retry, MISSION_UNIT)
    assert [m.confirmation for m in sent] == [1]  # retransmission
    box = box.acked(cid)
    assert box.due(10 * retry, retry, MISSION_UNIT)[1] == [] and box.pending == ()


def test_inbox_delivers_each_id_once() -> None:
    inbox, new1 = Inbox().receive(5)
    inbox, new2 = inbox.receive(5)
    assert (new1, new2) == (True, False)


def test_operator_script_parses() -> None:
    assert parse_script("2 leave_base; 1.0 task 3 4") == ((1.0, parse_order("task 3 4")), (2.0, parse_order("leave_base")))
    with pytest.raises(ValueError, match="unknown command"):
        parse_order("fly")


# --- links: UDP and seeded loss ---------------------------------------------------------------------


def free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def test_udp_link_carries_pure_mavlink_datagrams() -> None:
    link = UdpLink({"up": ("127.0.0.1", free_port())})
    reader = link.stream_reader(StreamIn(MavlinkFrame, depth=2, service="up"))
    writer = link.stream_writer(StreamOut(MavlinkFrame, service="up"))
    _, frames = pack([heartbeat(dialect.MAV_TYPE_GCS)] * 3, OPERATOR, 0, T)
    for f in frames:
        writer.write(f)
    got: tuple[MavlinkFrame, ...] = ()
    for _ in range(100):  # loopback delivery is fast but asynchronous
        got += reader.take()
        if len(got) >= 2:
            break
    assert [frame_bytes(f) for f in got] == [frame_bytes(f) for f in frames[1:]]  # depth 2: oldest dropped
    assert all(f.header.stamp_ns == 0 for f in got)  # the wire has no larry header


def test_udp_link_refuses_other_payloads_and_events() -> None:
    link = UdpLink({"up": ("127.0.0.1", free_port())})
    with pytest.raises(TypeError, match="only MavlinkFrame"):
        link.stream_writer(StreamOut(Distance, service="up"))
    from larry.messages import DistanceEvent

    with pytest.raises(TypeError, match="events cannot cross a link"):
        link.event_reader(EventIn(DistanceEvent, service="up"))


def test_loss_is_seeded_and_reproducible() -> None:
    def survivors(seed: int) -> list[float]:
        bus = Bus()
        tx = Lossy(bus.transport("tx"), {"s": Loss(0.5, seed)})
        reader = bus.transport("rx").stream_reader(StreamIn(Distance, depth=64, service="s"))
        writer = tx.stream_writer(StreamOut(Distance, service="s"))
        for i in range(64):
            writer.write(Distance(distance_in_meters=float(i)))
        return [d.distance_in_meters for d in reader.take()]

    assert survivors(1) == survivors(1)
    assert survivors(1) != survivors(2)
    assert 16 < len(survivors(1)) < 48


@pytest.mark.parametrize(
    "links,match",
    [
        ({"cu_uplink": {"udp": "nohost"}}, r"links\.cu_uplink\.udp: expected 'host:port'"),
        ({"cu_uplink": {"udp": "127.0.0.1:1", "loss": 1.5}}, r"links\.cu_uplink\.loss"),
        ({"guidance": {"udp": "127.0.0.1:1"}}, r"links\.guidance: a link must be a declared stream service of larry::MavlinkFrame"),
        ({"cu_uplink": {"udp": "127.0.0.1:14602"}}, r"address used by more than one link"),
    ],
)
def test_link_config_errors(links: dict[str, Any], match: str) -> None:
    with pytest.raises(ConfigError, match=match):
        load(BASE, MAV, override={"links": links})


# --- the system over MAVLink, in lockstep -------------------------------------------------------------


def transports(kind: str) -> Any:
    if kind == "iceoryx2":
        return lambda name: IoxTransport(f"{name}_mav_{next(_unique)}", iox2.ServiceType.Local)
    return lockstep_transports(kind)


def mav_trace(
    ticks: int = 120,
    kind: str = "memory",
    override: dict[str, Any] | None = None,
    replace: Instance | None = None,
    overlays: tuple[Path, ...] = (MAV,),
) -> list[TickRecord]:
    cfg = load(BASE, *overlays, override=override)
    graph = cfg.graph if replace is None else cfg.graph.replace(replace.name, replace)
    make = with_links(cfg, transports(kind), udp=False)
    trace: list[TickRecord] = []
    run_lockstep([(i, make(i.name)) for i in graph.instances], ManualClock(), PERIOD, ticks, on_tick=trace.append)
    return trace


def outputs(trace: list[TickRecord], node: str, port: str) -> list[Any]:
    return [x for r in trace if r.node == node for x in getattr(r.outputs, port)]


def received(trace: list[TickRecord], node: str, port: str) -> list[Any]:
    return [m for r in trace if r.node == node for m in unpack(getattr(r.inputs, port))]


def final_truth(trace: list[TickRecord]) -> State:
    return outputs(trace, "ultrasonic_sensor", "truth")[-1]


def phases(trace: list[TickRecord]) -> list[Phase]:
    return [Phase(c.phase) for c in outputs(trace, "mission", "transitions")]


def test_over_mavlink_obstacle_case() -> None:
    trace = mav_trace(ticks=260)
    assert phases(trace) == [Phase.READY, Phase.LEAVE_BASE, Phase.DRIVE_TO_TASK, Phase.CONTROLLED_STOP]
    [brake] = outputs(trace, "cu_link", "brake")  # the brake crossed the link, once
    assert brake.engaged
    final = final_truth(trace)
    assert abs(final.velocity[0]) < 0.01 and 20.0 < final.position[0] < 24.0  # wall at 25 m
    assert not outputs(trace, "ultrasonic_sensor", "health")  # no WALL_WAS_HIT
    assert outputs(trace, "cu_bridge", "vehicle_state")  # R-F-02: state came back over the link
    # The handover crossed the link both ways: each maneuver change once (the first: the
    # initial HOLD), and the CU's LEAVE_BASE "done" came back.
    requests = [m for m in received(trace, "cu_link", "uplink") if isinstance(m, CommandLong) and m.command == dialect.LARRY_CMD_MANEUVER]
    M = dialect
    assert [int(m.param2) for m in requests] == [M.LARRY_MANEUVER_HOLD, M.LARRY_MANEUVER_LEAVE_BASE, M.LARRY_MANEUVER_FOLLOW_GUIDANCE, M.LARRY_MANEUVER_HOLD]
    assert any(s.done and Maneuver(s.maneuver) is Maneuver.LEAVE_BASE for s in outputs(trace, "cu_bridge", "cu_status"))


def test_over_mavlink_battery_low_case() -> None:
    trace = mav_trace(ticks=300, overlays=(MAV, BATTERY))
    assert phases(trace) == [Phase.READY, Phase.LEAVE_BASE, Phase.DRIVE_TO_TASK, Phase.RETURN_TO_BASE, Phase.IDLE_AT_BASE]
    assert abs(final_truth(trace).position[0]) < 0.5
    statuses = [m for m in received(trace, "operator", "downlink") if isinstance(m, LarryStatus)]
    assert statuses[-1].phase == dialect.LARRY_PHASE_IDLE_AT_BASE  # telemetry, over the lossy link
    assert any(m.health & dialect.LARRY_HEALTH_BATTERY_LOW for m in statuses)


@pytest.mark.parametrize("kind", ["iceoryx2", "zmq"])
def test_mavlink_lockstep_traces_are_identical_across_transports(kind: str) -> None:
    reference, other = mav_trace(ticks=100), mav_trace(ticks=100, kind=kind)
    assert len(reference) == len(other)
    for ra, rb in zip(reference, other):
        assert ra == rb, f"{kind} diverged at k={ra.k} node={ra.node}"


LOSSY = {
    "links": {"op_uplink": {"loss": 0.5, "seed": 7}, "op_downlink": {"loss": 0.5, "seed": 8}},
    "nodes": {"operator": {"params": {"script": "0.5 start_up; 0.5 leave_base; 1.0 task 30 0; 1.5 abort; 2.0 return_to_base"}}},
}


def verdicts(trace: list[TickRecord]) -> list[tuple[int, CommandResult]]:
    return [(v.command_id, CommandResult(v.result)) for v in outputs(trace, "mission", "verdicts")]


def test_commands_are_judged_once_and_acked_with_the_verdict_under_seeded_loss() -> None:
    trace = mav_trace(ticks=200, override=LOSSY)
    delivered = outputs(trace, "operator_bridge", "commands")
    ids = [c.command_id for c in delivered]
    assert sorted(ids) == [1, 2, 3, 4, 5]  # each once, despite retransmissions
    assert ids != sorted(ids)  # with this seed, loss reorders them: the ID, not arrival order, identifies a command
    assert {c.command_id: OperatorCommandKind(c.kind) for c in delivered}[3] is OperatorCommandKind.TASK
    assert sorted(verdicts(trace)) == [(i, CommandResult.ACCEPTED) for i in range(1, 6)]
    acks = {command_id(m) for m in received(trace, "operator", "downlink") if isinstance(m, CommandAck)}
    assert acks == {1, 2, 3, 4, 5}  # the operator heard an ack for every command
    sent = [m for r in trace if r.node == "operator" for m in unpack(r.outputs.uplink) if isinstance(m, CommandLong)]
    assert any(m.confirmation > 0 for m in sent)  # loss forced retries
    assert mav_trace(ticks=200, override=LOSSY) == trace  # and the run is reproducible


OVERTAKEN = {
    "links": {"op_uplink": {"loss": 0.5, "seed": 1}, "op_downlink": {"loss": 0.5, "seed": 101}},
    "nodes": {"operator": {"params": {"script": "0.5 start_up; 0.5 leave_base; 1.0 task 30 0"}}},
}


def test_a_command_that_overtakes_its_predecessor_is_retried_later() -> None:
    # E-15: with this seed, LEAVE_BASE (#2) arrives before START_UP (#1).
    trace = mav_trace(ticks=80, override=OVERTAKEN)
    assert verdicts(trace) == [
        (3, CommandResult.ACCEPTED),  # TASK: valid at base
        (2, CommandResult.TEMPORARILY_REJECTED),  # LEAVE_BASE before START_UP: "valid later"
        (1, CommandResult.ACCEPTED),
        (2, CommandResult.ACCEPTED),  # the operator's retry, delivered again
    ]
    acks = [(command_id(m), m.result) for m in received(trace, "operator", "downlink") if isinstance(m, CommandAck)]
    assert (2, dialect.MAV_RESULT_TEMPORARILY_REJECTED) in acks and acks[-1] == (2, dialect.MAV_RESULT_ACCEPTED)
    assert phases(trace)[:2] == [Phase.READY, Phase.LEAVE_BASE]


def test_telemetry_is_latest_value() -> None:
    trace = mav_trace(ticks=60, override=LOSSY)
    statuses = [m for m in received(trace, "operator", "downlink") if isinstance(m, LarryStatus)]
    sent = [m for r in trace if r.node == "operator_bridge" for m in unpack(r.outputs.downlink) if isinstance(m, LarryStatus)]
    assert 0 < len(statuses) < len(sent)  # some were lost, and none was resent
    assert all(not math.isnan(m.obstacle_distance) for m in statuses[1:])


# --- heartbeat loss: the control unit stops by itself ------------------------------------------------


@final
@dataclass(frozen=True, slots=True)
class DiesAt(AbstractNode[BridgeState, BridgeInputs, BridgeOutputs]):
    """The control-unit bridge, until the mission unit "dies" at `die_at_s`."""

    inner: ControlUnitBridge
    die_at_s: float
    name: str = "cu_bridge"

    @override
    def init(self) -> BridgeState:
        return self.inner.init()

    @override
    def step(self, state: BridgeState, inputs: BridgeInputs, t: Time, /) -> tuple[BridgeState, BridgeOutputs]:
        if t >= self.die_at_s * NS_PER_S:
            return state, BridgeOutputs()
        return self.inner.step(state, inputs, t)


def test_mission_unit_heartbeat_loss_makes_a_controlled_stop() -> None:
    wiring = load(BASE, MAV).graph.instance("cu_bridge").wiring
    trace = mav_trace(ticks=200, replace=Instance(DiesAt(ControlUnitBridge(), die_at_s=12.0), wiring))
    final = final_truth(trace)
    # Dies at 12 s, driving (x ~ 9 m); the CU notices 3 s later (x ~ 15 m) and stops gently.
    assert phases(trace)[:3] == [Phase.READY, Phase.LEAVE_BASE, Phase.DRIVE_TO_TASK]
    assert abs(final.velocity[0]) < 0.01 and final.position[0] < 19.5  # short of the brake threshold (20 m)
    assert not outputs(trace, "cu_link", "brake")  # by itself: no emergency brake involved
    after = [r.outputs for r in trace if r.node == "cu_link" and r.t > 15.5 * NS_PER_S]
    assert after and all(tuple(o.guidance[0].velocity) == (0.0, 0.0) for o in after)
    assert all(Maneuver(o.maneuver[0].maneuver) is Maneuver.HOLD for o in after)


def test_controlled_stop_latches_and_waits_for_the_first_heartbeat() -> None:
    link = ControlUnitLink(heartbeat_timeout_s=3.0)
    _, mu_heartbeat = pack([heartbeat(dialect.MAV_TYPE_ONBOARD_CONTROLLER)], MISSION_UNIT, 0, 0)
    _, setpoint = pack([guidance_to_mavlink(Guidance(velocity=(2.0, 0.0)), OPERATOR)], MISSION_UNIT, 1, 0)

    def go(state: LinkState, frames: tuple[MavlinkFrame, ...], t_s: float) -> tuple[LinkState, float]:
        state, out = link.step(state, LinkInputs(frames, (), ()), round(t_s * NS_PER_S))
        return state, out.guidance[-1].velocity[0]

    state, vx = go(link.init(), setpoint, 0.0)
    assert vx == 0.0  # not connected yet: hold
    state, vx = go(state, mu_heartbeat + setpoint, 0.1)
    assert vx == 2.0 and not state.controlled_stop
    state, vx = go(state, setpoint, 3.2)  # 3.1 s without a heartbeat
    assert vx == 0.0 and state.controlled_stop
    state, vx = go(state, mu_heartbeat + setpoint, 3.3)
    assert vx == 0.0 and state.controlled_stop  # latched


# --- free-running: processes, UDP links, iceoryx2 -------------------------------------------------------


@pytest.mark.skipif(os.environ.get("LARRY_SKIP_PROCESS_TESTS") == "1", reason="multi-process test disabled")
def test_free_running_over_udp_with_operator_cli(tmp_path: Path) -> None:
    overlay = tmp_path / "fast.toml"
    overlay.write_text(  # a short mission in real time: leave 1 m, then a wall 7 m from base (brake 3.5 m before it)
        "[nodes.ultrasonic_sensor.params]\nwall_x_m = 7.0\n[nodes.emergency_brake.params]\nthreshold_m = 3.5\n"
        "[nodes.control_unit.params]\nleave_distance_m = 1.0\n"
        "[nodes.operator.params]\nretry_s = 0.2\n"  # many retries in a short test: acks are near-certain
    )
    cfg = ["-O", str(MAV), "-O", str(overlay)]
    log = (tmp_path / "system.log").open("w+")  # a file, not a pipe: a full pipe would stall the processes
    system = subprocess.Popen(
        [sys.executable, "-m", "larry.run", "launch", *cfg, "--group", "ultrasonic_sensor,control_unit,cu_link",
         "--exclude", "operator", "--seconds", "15", "--show", "emergency_brake", "--show", "ultrasonic_sensor"],
        stdout=log, stderr=subprocess.STDOUT, text=True, cwd=ROOT,
    )  # fmt: skip
    operator = subprocess.run(
        [sys.executable, "-m", "fakes.operator_cli", *cfg, "--send", "start_up", "--send", "task 30 0", "--send", "leave_base", "--seconds", "13"],
        stdin=subprocess.DEVNULL, capture_output=True, text=True, cwd=ROOT, timeout=30,
    )  # fmt: skip
    system.wait(timeout=30)
    out = log.read() if log.seek(0) == 0 else ""
    assert system.returncode == 0, out
    assert "ack #1 START_UP: ACCEPTED" in operator.stdout and "ack #2 TASK: ACCEPTED" in operator.stdout, operator.stdout
    assert "ack #3 LEAVE_BASE: ACCEPTED" in operator.stdout, operator.stdout  # maybe after TEMPORARILY_REJECTED
    assert "status: phase=CONTROLLED_STOP" in operator.stdout and "state: x=" in operator.stdout, operator.stdout
    assert "emergency_brake    brake=[BrakeCommand(" in out and "WALL_WAS_HIT" not in out
    positions = [float(x) for x in re.findall(r"truth=\[State\(header=Header\(stamp_ns=\d+\), position=\[([\d.]+),", out)]
    assert positions and 3.5 < positions[-1] < 6.5
