"""Commands with an ID, acknowledgement, and retry (about-larry.md R-I-02). Pure state.

Sender: `Outbox`. `submit` gives a command the next ID. `due(t)` returns the
COMMAND_LONGs to send at time t: new commands at once, then every `retry_s`
until `acked`. There is no retry limit: the requirement is "retry until
acknowledged". `confirmation` counts retransmissions (MAVLink convention).

Receiver: `Inbox`. Acknowledge every copy (an ack can be lost too), but deliver
a command ID only once. It remembers the last `INBOX_SIZE` IDs.

Receiver whose ack carries a verdict from another node: `Replies`. The
operator bridge delivers a new command to the state machine and acks it only
when the verdict comes back (the reply to its request, in the same instant). It re-acks a retransmitted
copy with the stored verdict, and stays silent while the verdict is pending
(the sender retries). A TEMPORARILY_REJECTED verdict is not stored, so the
sender's next retry is delivered again: "retry later" (docs/mission.md §3).

All are frozen values carried in a node's state, so the logic runs
identically in sim, real time, and replay. Heartbeat loss is not here: a
bridge detects it with a Deadline trigger on its link input.
"""

from dataclasses import dataclass, replace

from larry.core.clock import Duration, Time
from larry.mavlink.codec import Endpoint
from larry.mavlink import dialect
from larry.mavlink.translate import CommandAck, CommandLong, Params, ack_to, command_id, command_long, sender

ID_LIMIT = 2**24  # IDs travel in a float (param1): exact below 2^24
INBOX_SIZE = 64


@dataclass(frozen=True, slots=True)
class Pending:
    """One command in the Outbox, not yet acknowledged."""

    command_id: int
    command: int  # MAV_CMD
    params: Params
    due: Time
    """When to send it next: the submit time, then the last send + retry."""
    sent: int = 0  # transmissions so far


@dataclass(frozen=True, slots=True)
class Outbox:
    """The sender side: commands waiting for their ack (see the module docstring)."""

    pending: tuple[Pending, ...] = ()
    """In order of submission."""
    next_id: int = 1
    """The ID of the next submitted command, in 1 .. ID_LIMIT - 1 (it wraps)."""

    def submit(self, command: int, params: Params, t: Time) -> tuple["Outbox", int]:
        """Queue a command (MAV_CMD `command`) to send at t. Returns the new outbox and the command's ID."""
        cid = self.next_id
        nxt = cid % (ID_LIMIT - 1) + 1  # 1 .. ID_LIMIT-1; 0 means "none"
        return Outbox((*self.pending, Pending(cid, command, params, t)), nxt), cid

    def due(self, t: Time, retry: Duration, target: Endpoint) -> tuple["Outbox", list[CommandLong]]:
        """The COMMAND_LONGs to send to `target` at t; each sent command is due again at t + retry."""
        out: list[CommandLong] = []
        pending: list[Pending] = []
        for p in self.pending:
            if p.due <= t:
                out.append(command_long(p.command, p.command_id, p.params, p.sent, target))
                p = replace(p, due=t + retry, sent=p.sent + 1)
            pending.append(p)
        return replace(self, pending=tuple(pending)), out

    def acked(self, command_id: int) -> "Outbox":
        """Drop the command with this ID (any ack ends its retries). An unknown ID changes nothing."""
        return replace(self, pending=tuple(p for p in self.pending if p.command_id != command_id))


@dataclass(frozen=True, slots=True)
class Inbox:
    """The receiver side: delivers each command ID once (see the module docstring)."""

    seen: tuple[int, ...] = ()
    """The last INBOX_SIZE IDs received, newest last."""

    def receive(self, command_id: int) -> tuple["Inbox", bool]:
        """(inbox', is_new). An ID that dropped out of `seen` counts as new again."""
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
    """The receiver side whose ack carries another node's verdict (see the module docstring)."""

    awaiting: tuple[Awaiting, ...] = ()
    """Delivered commands whose verdict has not come back. At most INBOX_SIZE; the oldest drop."""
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
