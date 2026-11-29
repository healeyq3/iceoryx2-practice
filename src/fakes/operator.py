"""The fake operator's logic, for the `fake.operator` node (scripted).

Pure: `step` takes the frames that arrived and the commands to send now, and
returns the frames to send plus human-readable events (acks, telemetry).
Commands are retried until acknowledged (larry.mavlink.reliable.Outbox). An ack
with TEMPORARILY_REJECTED ("valid later", docs/mission.md §3) does not end the retries.
"""

from dataclasses import dataclass, field

from larry.core.clock import Time
from larry.mavlink import dialect
from larry.mavlink.codec import MISSION_UNIT, OPERATOR, MavMessage, pack, unpack
from larry.core.clock import seconds
from larry.mavlink.reliable import Outbox
from larry.mavlink.translate import CommandAck, LarryStatus, LocalPosition, command_id, heartbeat, operator_params
from larry.messages import Header, MavlinkFrame, OperatorCommand, OperatorCommandKind

NAMES = {k.name.lower(): k for k in OperatorCommandKind}
"""Script word -> command kind: `start_up`, `task`, ..."""
RESULTS = {v: k.removeprefix("MAV_RESULT_") for k, v in vars(dialect).items() if k.startswith("MAV_RESULT_") and isinstance(v, int)}
"""MAV_RESULT value -> readable name, for events."""
PHASES = {v: k.removeprefix("LARRY_PHASE_") for k, v in vars(dialect).items() if k.startswith("LARRY_PHASE_") and isinstance(v, int)}
"""LARRY_PHASE value -> readable name, for events."""


@dataclass(frozen=True, slots=True)
class Order:
    """A command the operator wants sent: `task 10 5`, `start_up`, ..."""

    kind: OperatorCommandKind
    target: tuple[float, float] = (0.0, 0.0)
    """Task location (m, local frame); TASK only."""


def parse_order(text: str) -> Order:
    """`"task 10 5"` -> Order(TASK, (10, 5)); `"start_up"` -> Order(START_UP). Raises ValueError on a bad order."""
    words = text.split()
    if not words or words[0] not in NAMES:
        raise ValueError(f"unknown command {text!r}; known: {sorted(NAMES)}")
    kind = NAMES[words[0]]
    if kind is OperatorCommandKind.TASK:
        if len(words) != 3:
            raise ValueError("usage: task X Y")
        return Order(kind, (float(words[1]), float(words[2])))
    if len(words) != 1:
        raise ValueError(f"{words[0]} takes no arguments")
    return Order(kind)


def parse_script(script: str) -> tuple[tuple[float, Order], ...]:
    """`"1.0 start_up; 2.5 task 10 5"` -> ((1.0, START_UP), (2.5, TASK (10, 5))).

    Times are seconds after the start, and the result is sorted by them.
    Empty items are skipped. Raises ValueError on a bad item.
    """
    out: list[tuple[float, Order]] = []
    for item in filter(None, (s.strip() for s in script.split(";"))):
        at, _, rest = item.partition(" ")
        out.append((float(at), parse_order(rest)))
    return tuple(sorted(out, key=lambda x: x[0]))


@dataclass(frozen=True, slots=True)
class OperatorState:
    """The fake operator's link state, carried from one step to the next."""

    seq: int = 0
    """The next MAVLink sequence number."""
    outbox: Outbox = field(default_factory=Outbox)
    """Commands sent and not yet finally acknowledged."""
    sent: tuple[tuple[int, str], ...] = ()  # (command ID, name), for readable acks


def step(
    state: OperatorState, frames: tuple[MavlinkFrame, ...], orders: list[Order], t: Time, *, retry_s: float, beat: bool
) -> tuple[OperatorState, tuple[MavlinkFrame, ...], list[str]]:
    """One step of the operator's link at t.

    Reads acks and telemetry from `frames`, submits `orders`, and sends what
    the outbox has due (new commands and retries), plus a HEARTBEAT if `beat`.

    Returns:
        The new state, the frames to send, and readable event lines.
    """
    outbox, sent = state.outbox, state.sent
    events: list[str] = []
    for m in unpack(frames):
        if isinstance(m, CommandAck):
            cid = command_id(m)
            # Report only acks of pending commands: re-acks of finished ones are noise.
            if any(p.command_id == cid for p in outbox.pending):
                name = dict(sent).get(cid, "?")
                later = m.result == dialect.MAV_RESULT_TEMPORARILY_REJECTED
                events.append(f"ack #{cid} {name}: {RESULTS.get(m.result, m.result)}{' (will retry)' if later else ''}")
            # TEMPORARILY_REJECTED means "valid later": keep retrying.
            if m.result != dialect.MAV_RESULT_TEMPORARILY_REJECTED:
                outbox = outbox.acked(cid)
        elif isinstance(m, LarryStatus):
            events.append(
                f"status: phase={PHASES.get(m.phase, m.phase)} health={m.health:#x} "
                f"last_command=#{m.last_command_id} obstacle={m.obstacle_distance:.2f} m"
            )
        elif isinstance(m, LocalPosition):
            events.append(f"state: x={m.x:.2f} y={m.y:.2f} vx={m.vx:.2f} vy={m.vy:.2f}")

    for order in orders:
        cmd = OperatorCommand(Header(t), 0, order.kind, order.target)  # ID 0: the outbox assigns the real one
        outbox, cid = outbox.submit(*operator_params(cmd), t)
        sent = (*sent, (cid, order.kind.name))[-64:]
        events.append(f"send #{cid} {order.kind.name}")

    outbox, send = outbox.due(t, seconds(retry_s), MISSION_UNIT)
    retries = [m for m in send if m.confirmation > 0]
    events += [f"retry #{command_id(m)} (attempt {m.confirmation + 1})" for m in retries]
    out: list[MavMessage] = list(send)
    if beat:
        out.append(heartbeat(dialect.MAV_TYPE_GCS))
    seq, frames_out = pack(out, OPERATOR, state.seq, t)
    return OperatorState(seq, outbox, sent), frames_out, events
