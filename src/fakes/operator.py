"""The fake operator's logic, shared by the `fake.operator` node (scripted, for
lockstep and tests) and the interactive CLI (`python -m fakes.operator_cli`).

Pure: `step` takes the frames that arrived and the commands to send now, and
returns the frames to send plus human-readable events (acks, telemetry).
Commands are retried until acknowledged (larry.mavlink.reliable.Outbox). An ack
with TEMPORARILY_REJECTED ("valid later", E-15) does not end the retries.
"""

from dataclasses import dataclass, field

from larry.clock import Time
from larry.mavlink import dialect
from larry.mavlink.codec import MISSION_UNIT, OPERATOR, MavMessage, pack, unpack
from larry.mavlink.reliable import Liveness, Outbox, every, seconds
from larry.mavlink.translate import CommandAck, Heartbeat, LarryStatus, LocalPosition, command_id, heartbeat, operator_params
from larry.messages import MavlinkFrame, OperatorCommand, OperatorCommandKind

NAMES = {k.name.lower(): k for k in OperatorCommandKind}
RESULTS = {v: k.removeprefix("MAV_RESULT_") for k, v in vars(dialect).items() if k.startswith("MAV_RESULT_") and isinstance(v, int)}
PHASES = {v: k.removeprefix("LARRY_PHASE_") for k, v in vars(dialect).items() if k.startswith("LARRY_PHASE_") and isinstance(v, int)}


@dataclass(frozen=True, slots=True)
class Order:
    """A command the operator wants sent: `task 10 5`, `start_up`, ..."""

    kind: OperatorCommandKind
    target: tuple[float, float] = (0.0, 0.0)


def parse_order(text: str) -> Order:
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
    """`"1.0 start_up; 2.5 task 10 5"` -> ((1.0, START_UP), (2.5, TASK (10, 5)))."""
    out: list[tuple[float, Order]] = []
    for item in filter(None, (s.strip() for s in script.split(";"))):
        at, _, rest = item.partition(" ")
        out.append((float(at), parse_order(rest)))
    return tuple(sorted(out, key=lambda x: x[0]))


@dataclass(frozen=True, slots=True)
class OperatorState:
    seq: int = 0
    outbox: Outbox = field(default_factory=Outbox)
    mu: Liveness = field(default_factory=Liveness)
    sent: tuple[tuple[int, str], ...] = ()  # (command ID, name), for readable acks
    last_heartbeat: Time | None = None


def step(
    state: OperatorState, frames: tuple[MavlinkFrame, ...], orders: list[Order], t: Time, *, retry_s: float, heartbeat_s: float
) -> tuple[OperatorState, tuple[MavlinkFrame, ...], list[str]]:
    outbox, mu, sent = state.outbox, state.mu, state.sent
    events: list[str] = []
    for m in unpack(frames):
        if isinstance(m, Heartbeat):
            mu = mu.heard(t)
        elif isinstance(m, CommandAck):
            cid = command_id(m)
            if any(p.command_id == cid for p in outbox.pending):
                name = dict(sent).get(cid, "?")
                later = m.result == dialect.MAV_RESULT_TEMPORARILY_REJECTED
                events.append(f"ack #{cid} {name}: {RESULTS.get(m.result, m.result)}{' (will retry)' if later else ''}")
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
        cmd = OperatorCommand(kind=order.kind, target=order.target)
        outbox, cid = outbox.submit(*operator_params(cmd), t)
        sent = (*sent, (cid, order.kind.name))[-64:]
        events.append(f"send #{cid} {order.kind.name}")

    outbox, send = outbox.due(t, seconds(retry_s), MISSION_UNIT)
    retries = [m for m in send if m.confirmation > 0]
    events += [f"retry #{command_id(m)} (attempt {m.confirmation + 1})" for m in retries]
    out: list[MavMessage] = list(send)
    last_heartbeat = state.last_heartbeat
    if every(last_heartbeat, t, seconds(heartbeat_s)):
        out.append(heartbeat(dialect.MAV_TYPE_GCS))
        last_heartbeat = t
    seq, frames_out = pack(out, OPERATOR, state.seq, t)
    return OperatorState(seq, outbox, mu, sent, last_heartbeat), frames_out, events
