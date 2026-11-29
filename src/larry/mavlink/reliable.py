"""Commands with an ID, acknowledgement, and retry (about-larry.md R-I-02). Pure state.

Sender: `Outbox`. `submit` gives a command the next ID. `due(t)` returns the
COMMAND_LONGs to send at tick t: new commands at once, then every `retry_s`
until `acked`. There is no retry limit: the requirement is "retry until
acknowledged". `confirmation` counts retransmissions (MAVLink convention).

Receiver: `Inbox`. Acknowledge every copy (an ack can be lost too), but deliver
a command ID only once. It remembers the last `INBOX_SIZE` IDs.

Receiver whose ack carries a verdict from another node (E-14): `Replies`. The
operator bridge delivers a new command to the state machine and acks it only
when the verdict comes back (a tick or two later). It re-acks a retransmitted
copy with the stored verdict, and stays silent while the verdict is pending
(the sender retries). A TEMPORARILY_REJECTED verdict is not stored, so the
sender's next retry is delivered again: "retry later" (docs/mission.md §4).

Heartbeat: `Liveness` is "when did I last hear from the peer". Both are frozen
values carried in a node's state, so the logic runs identically in lockstep,
free-running, and replay.
"""

from dataclasses import dataclass, replace

from larry.clock import NS_PER_S, Duration, Time
from larry.mavlink.codec import Endpoint
from larry.mavlink import dialect
from larry.mavlink.translate import CommandAck, CommandLong, Params, ack_to, command_id, command_long, sender

ID_LIMIT = 2**24  # IDs travel in a float (param1): exact below 2^24
INBOX_SIZE = 64


@dataclass(frozen=True, slots=True)
class Pending:
    command_id: int
    command: int  # MAV_CMD
    params: Params
    due: Time
    sent: int = 0  # transmissions so far


@dataclass(frozen=True, slots=True)
class Outbox:
    pending: tuple[Pending, ...] = ()
    next_id: int = 1

    def submit(self, command: int, params: Params, t: Time) -> tuple["Outbox", int]:
        cid = self.next_id
        nxt = cid % (ID_LIMIT - 1) + 1  # 1 .. ID_LIMIT-1; 0 means "none"
        return Outbox((*self.pending, Pending(cid, command, params, t)), nxt), cid

    def due(self, t: Time, retry: Duration, target: Endpoint) -> tuple["Outbox", list[CommandLong]]:
        out: list[CommandLong] = []
        pending: list[Pending] = []
        for p in self.pending:
            if p.due <= t:
                out.append(command_long(p.command, p.command_id, p.params, p.sent, target))
                p = replace(p, due=t + retry, sent=p.sent + 1)
            pending.append(p)
        return replace(self, pending=tuple(pending)), out

    def acked(self, command_id: int) -> "Outbox":
        return replace(self, pending=tuple(p for p in self.pending if p.command_id != command_id))


@dataclass(frozen=True, slots=True)
class Inbox:
    seen: tuple[int, ...] = ()

    def receive(self, command_id: int) -> tuple["Inbox", bool]:
        """(inbox', is_new)."""
        if command_id in self.seen:
            return self, False
        return Inbox((*self.seen, command_id)[-INBOX_SIZE:]), True


@dataclass(frozen=True, slots=True)
class Awaiting:
    """A delivered command whose verdict is pending: what its ack needs."""

    command_id: int
    command: int  # MAV_CMD
    sender: Endpoint


@dataclass(frozen=True, slots=True)
class Replies:
    awaiting: tuple[Awaiting, ...] = ()
    answered: tuple[tuple[int, int], ...] = ()  # (command ID, MAV_RESULT), newest last

    def receive(self, m: CommandLong) -> tuple["Replies", bool, CommandAck | None]:
        """(replies', deliver, ack now). New: deliver, ack later. Answered: re-ack. Pending: nothing."""
        cid = command_id(m)
        for answered_id, result in self.answered:
            if answered_id == cid:
                return self, False, ack_to(m.command, cid, result, sender(m))
        if any(a.command_id == cid for a in self.awaiting):
            return self, False, None
        awaiting = (*self.awaiting, Awaiting(cid, m.command, sender(m)))[-INBOX_SIZE:]
        return replace(self, awaiting=awaiting), True, None

    def answer(self, cid: int, result: int) -> tuple["Replies", CommandAck | None]:
        """The verdict for a delivered command -> its ack (None if it was not awaited)."""
        match = [a for a in self.awaiting if a.command_id == cid]
        if not match:
            return self, None
        awaiting = tuple(a for a in self.awaiting if a.command_id != cid)
        answered = self.answered
        if result != dialect.MAV_RESULT_TEMPORARILY_REJECTED:
            answered = (*answered, (cid, result))[-INBOX_SIZE:]
        return Replies(awaiting, answered), ack_to(match[0].command, cid, result, match[0].sender)


@dataclass(frozen=True, slots=True)
class Liveness:
    last_heard: Time | None = None

    def heard(self, t: Time) -> "Liveness":
        return Liveness(t)

    def alive(self, t: Time, timeout: Duration) -> bool:
        return self.last_heard is not None and t - self.last_heard <= timeout

    def lost(self, t: Time, timeout: Duration) -> bool:
        """Heard once, but not within `timeout` (never-heard is "not connected yet")."""
        return self.last_heard is not None and t - self.last_heard > timeout


def seconds(s: float) -> Duration:
    return round(s * NS_PER_S)


def every(last: Time | None, t: Time, period: Duration) -> bool:
    """Is a periodic message (heartbeat, telemetry) due at t?"""
    return last is None or t - last >= period
