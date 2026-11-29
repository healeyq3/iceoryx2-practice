"""MAVLink: the dialect, the codec, the translations, and reliable commands (larry.mavlink)."""

import subprocess
import sys
from typing import Any

import pytest
from pymavlink.dialects.v20 import common  # pyright: ignore[reportMissingTypeStubs]

from larry.core.clock import NS_PER_S, Time
from larry.mavlink import dialect
from larry.mavlink.codec import MISSION_UNIT, OPERATOR, decode, encode, frame_bytes, from_ms, pack, to_frame, to_ms, unpack
from larry.mavlink.reliable import Inbox, Outbox, Replies
from larry.mavlink.translate import (
    NO_PARAMS,
    CommandLong,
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
from larry.messages import BrakeCommand, Guidance, Header, OperatorCommand, OperatorCommandKind, VehicleState

T = 1_000 * NS_PER_S  # some time, whole milliseconds
# --- the dialect -----------------------------------------------------------------------


def test_generated_dialect_is_fresh() -> None:
    result = subprocess.run([sys.executable, "-m", "larry.cli", "gen", "--check"], capture_output=True, text=True)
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
    from pymavlink.dialects.v20 import all as everything  # pyright: ignore[reportMissingTypeStubs]

    assert dialect.MAVLink_larry_status_message.id not in everything.mavlink_map
    assert dialect.MAVLink_larry_cu_status_message.id not in everything.mavlink_map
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
    m = guidance_to_mavlink(Guidance(Header(T), (1.0, 0.0)), OPERATOR)
    m.type_mask = 0  # a position + velocity + acceleration target
    assert guidance_from_mavlink(through_wire(m), T) is None


def test_state_round_trip() -> None:
    s = VehicleState(Header(T), (12.25, -1.5), (1.75, 0.25))
    assert state_from_mavlink(through_wire(state_to_mavlink(s)), T) == s


def test_brake_round_trip() -> None:
    b = BrakeCommand(Header(T), True, 4.5)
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



def test_replies_ack_with_the_verdict_and_reack_copies() -> None:
    cmd = through_wire(command_long(dialect.LARRY_CMD_START_UP, 3, NO_PARAMS, 0, MISSION_UNIT))
    assert isinstance(cmd, CommandLong)
    replies, deliver, now = Replies().receive(cmd)
    assert deliver and now is None  # new: deliver, ack when the verdict comes
    replies, deliver, now = replies.receive(cmd)
    assert not deliver and now is None  # pending: silent (the sender retries)
    replies, reply = replies.answer(3, dialect.MAV_RESULT_ACCEPTED)
    assert reply is not None and reply.result == dialect.MAV_RESULT_ACCEPTED
    _, deliver, now = replies.receive(cmd)
    assert not deliver and now is not None and now.result == dialect.MAV_RESULT_ACCEPTED  # answered: re-ack


def test_temporarily_rejected_is_judged_again() -> None:
    cmd = through_wire(command_long(dialect.LARRY_CMD_LEAVE_BASE, 4, NO_PARAMS, 0, MISSION_UNIT))
    replies, _, _ = Replies().receive(cmd)
    replies, _ = replies.answer(4, dialect.MAV_RESULT_TEMPORARILY_REJECTED)
    _, deliver, _ = replies.receive(cmd)
    assert deliver
