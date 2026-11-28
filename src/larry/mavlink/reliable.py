"""Commands with an ID, acknowledgement, and retry (about-larry.md R-I-02). Pure state.

Sender: `Outbox`. `submit` gives a command the next ID. `due(t)` returns the
COMMAND_LONGs to send at tick t: new commands at once, then every `retry_s`
until `acked`. There is no retry limit: the requirement is "retry until
acknowledged". `confirmation` counts retransmissions (MAVLink convention).

Receiver: `Inbox`. Acknowledge every copy (an ack can be lost too), but deliver
a command ID only once. It remembers the last `INBOX_SIZE` IDs.

Heartbeat: `Liveness` is "when did I last hear from the peer". Both are frozen
values carried in a node's state, so the logic runs identically in lockstep,
free-running, and replay.
"""

from dataclasses import dataclass, replace

from larry.clock import NS_PER_S, Duration, Time
from larry.mavlink.codec import Endpoint
from larry.mavlink.translate import CommandLong, Params, command_long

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
