"""Triggers: what makes a node step (control flow). Ports (larry.core.ports) are data flow.

A node declares its triggers; the *receiver* declares every trigger. A writer
only writes; it never knows who reacts (as an iceoryx2 notifier never knows
its listeners).

    def triggers(self) -> Triggers:
        return (OnWrite("distance"), Deadline("distance", self.timeout_ns))

| Trigger                       | Fires at                                                    | Cause      |
|-------------------------------|-------------------------------------------------------------|------------|
| (always)                      | the start time t0, once                                     | Start      |
| Every(period, name, offset)   | t0 + offset + k * period                                    | Tick(name) |
| OnWrite(port)                 | the write time of each write to input `port`                | Wrote(port)|
| Deadline(port, timeout)       | last write time (or t0) + timeout, if no write came by then | Missed(port)|
| WakeAt output (larry.core.ports)   | the time the node asked for in its latest step              | Woke       |

Three layers, each with its own job:
- A *trigger* (`Every`, `OnWrite`, `Deadline`) is a declaration: what the node
  wants to react to. The node returns them from `triggers()`; they never change.
- A *cause* (`Start`, `Tick`, `Wrote`, `Missed`, `Woke`) records that one trigger
  fired. It names which one, so the node can tell its triggers apart.
- An *activation* is one step: its time and every cause due at that time. All
  causes due at one time give one Activation(t, causes), so a node steps once
  per wave, never once per cause.

Write time = receive time. In sim (larry.runtime.sim) a write at t is received at t,
so a reader steps at the same t as the writer, in the next *wave* of that
instant. In real time (larry.runtime.realtime) the receive time is the clock reading
when the notification arrives. Either way the reader's t is when it learned
of the write; nothing is added to it.

`Schedule` is the trigger state of one node, kept by whatever owns time: the
sim conductor or the real-time loop. It never reads a clock: the time is
passed in. Both use the same Schedule, so both mean the same thing by "due".
"""

from collections.abc import Iterable
from dataclasses import dataclass, field
from typing import Final, final, override

from larry.core.clock import Duration, Time

# --- declarations -----------------------------------------------------------------------


@final
@dataclass(frozen=True, slots=True)
class Every:
    """Periodic: fires at t0 + offset + k * period, k = 0, 1, ...

    The cause is `Tick(name)`. Give each Every of a node its own name.
    """

    period: Duration
    """Nanoseconds; positive."""
    name: str = "period"
    """Tells several Every triggers of one node apart (`act.ticked(name)`)."""
    offset: Duration = 0
    """Nanoseconds after t0 of the first tick; not negative."""

    def __post_init__(self) -> None:
        if self.period <= 0:
            raise ValueError(f"Every({self.name!r}): period must be positive, got {self.period}")
        if self.offset < 0:
            raise ValueError(f"Every({self.name!r}): offset must not be negative, got {self.offset}")


@final
@dataclass(frozen=True, slots=True)
class OnWrite:
    """Fires when input `port` is written. The cause is `Wrote(port)`, at the write time."""

    port: str


@final
@dataclass(frozen=True, slots=True)
class Deadline:
    """Fires once if input `port` is not written for `timeout` (from t0, then from each write).

    The cause is `Missed(port)`, at the due time. After it fires, it waits for
    the next write to re-arm; it does not repeat.
    """

    port: str
    timeout: Duration
    """Nanoseconds; positive."""

    def __post_init__(self) -> None:
        if self.timeout <= 0:
            raise ValueError(f"Deadline({self.port!r}): timeout must be positive, got {self.timeout}")


type Trigger = Every | OnWrite | Deadline
type Triggers = tuple[Trigger, ...]
"""What `AbstractNode.triggers()` returns."""


# --- causes and activations ---------------------------------------------------------------


@final
@dataclass(frozen=True, slots=True)
class Start:
    """Cause: the node's first activation, at t0. Every node gets it, with no trigger declared."""


@final
@dataclass(frozen=True, slots=True)
class Tick:
    """Cause: the `Every` trigger with this `name` came due."""

    name: str


@final
@dataclass(frozen=True, slots=True)
class Wrote:
    """Cause: input `port` (with an `OnWrite`) was written since the node's last step."""

    port: str


@final
@dataclass(frozen=True, slots=True)
class Missed:
    """Cause: the `Deadline` on input `port` expired with no write."""

    port: str


@final
@dataclass(frozen=True, slots=True)
class Woke:
    """Cause: the time the node asked for in its WakeAt output came."""


type Cause = Start | Tick | Wrote | Missed | Woke

# Start and Woke carry no data, so one instance of each is enough.
START: Final = Start()
WOKE: Final = Woke()


@final
@dataclass(frozen=True, slots=True, repr=False)
class Activation:
    """Why and when a node steps: the step's only view of time.

    `Schedule.take` creates it; the runner passes it to `step` as `act`. A node
    tests its causes with the helpers below instead of matching `causes` itself.
    The helpers that take a parameter name the trigger to test, because a node
    can have several Every triggers (by name) and several inputs (by port).
    """

    t: Time
    """The step time: the time of the latest cause (scheduled time or receive time)."""
    causes: frozenset[Cause]
    """Every cause due at or before `t` (in sim: at `t`); never empty."""

    @override
    def __repr__(self) -> str:
        """Canonical: causes sorted (a frozenset's order changes from process to process)."""
        return f"Activation(t={self.t}, causes={{{', '.join(sorted(map(repr, self.causes)))}}})"

    @property
    def started(self) -> bool:
        """True on the node's first step (cause `Start`)."""
        return START in self.causes

    def ticked(self, name: str = "period") -> bool:
        """True if the `Every` named `name` is due. The default matches `Every`'s default name."""
        return Tick(name) in self.causes

    def wrote(self, port: str) -> bool:
        """True if input `port` was written (needs an `OnWrite(port)` trigger)."""
        return Wrote(port) in self.causes

    def missed(self, port: str) -> bool:
        """True if the `Deadline` on input `port` expired."""
        return Missed(port) in self.causes

    @property
    def woke(self) -> bool:
        """True if the time asked for in the WakeAt output came."""
        return WOKE in self.causes


# --- the time owner's side (conductor or real-time loop) ----------------------------------------------------------------------------


@final
@dataclass(slots=True)
class _Periodic:
    """The state of one `Every`."""

    every: Every
    k: int = 0
    """The index of the next tick: it is due at t0 + offset + k * period."""


@final
@dataclass(slots=True)
class _Deadline:
    """The state of one `Deadline`."""

    timeout: Duration
    due: Time | None
    """None: fired, waiting for the next write to re-arm."""


@final
@dataclass(slots=True)
class Schedule:
    """One node's trigger state, kept by the conductor or the real-time loop. Mutable; never reads a clock.

    The loop of its owner (larry.runtime.sim `Conductor`, larry.runtime.realtime
    `run_realtime`):

    - `Schedule.of(triggers, t0)`: once per node, at the start.
    - `next_time()`: when the node is next due (None: only a write can make it due).
    - `written(port, t)`: input `port` was written (received) at t.
    - `take(now)`: the activation of every cause due at or before `now`, or None.
    - `wake_at(w)`: the node's WakeAt output after a step (replaces the previous one).

    `take` gives the activation the time t of its latest cause: the scheduled
    time for periods, deadlines and wakeups, the receive time for writes.
    In sim, now == t exactly. In real time, now can be later than a scheduled
    time; periods skipped that way are counted in `missed_ticks`, not replayed.
    """

    t0: Time
    """The start time: `Start` is due at t0; periods and deadlines count from it."""
    _periodic: list[_Periodic] = field(default_factory=list[_Periodic])
    _on_write: frozenset[str] = frozenset()
    """The input ports with an OnWrite trigger."""
    _deadlines: dict[str, _Deadline] = field(default_factory=dict[str, _Deadline])
    _written: dict[str, Time] = field(default_factory=dict[str, Time])
    """OnWrite ports written but not yet taken -> the earliest write time."""
    _wake: Time | None = None
    """The pending WakeAt time, if any."""
    _started: bool = False
    """True once `Start` was taken."""
    missed_ticks: int = 0
    """Periods skipped because `take` came too late (real time only; sim keeps 0)."""

    @staticmethod
    def of(triggers: Iterable[Trigger], t0: Time) -> "Schedule":
        """The schedule of a node with these triggers, started at t0.

        The conductor calls it once per node at construction; the real-time loop
        calls it once, with t0 = the clock's reading at start. `Start` is due at t0,
        each `Every` at t0 + offset, each `Deadline` at t0 + timeout.
        Raises ValueError if two Every triggers share a name.
        """
        triggers = tuple(triggers)
        names = [tr.name for tr in triggers if isinstance(tr, Every)]
        if dupes := sorted({n for n in names if names.count(n) > 1}):
            raise ValueError(f"two Every triggers share the name(s) {dupes}")
        return Schedule(
            t0,
            [_Periodic(tr) for tr in triggers if isinstance(tr, Every)],
            frozenset(tr.port for tr in triggers if isinstance(tr, OnWrite)),
            {tr.port: _Deadline(tr.timeout, t0 + tr.timeout) for tr in triggers if isinstance(tr, Deadline)},
        )

    def _tick_time(self, p: _Periodic) -> Time:
        """When the next tick of `p` is due."""
        return self.t0 + p.every.offset + p.k * p.every.period

    def next_time(self) -> Time | None:
        """The earliest time at which `take` would return an activation; None if nothing is pending.

        Changes nothing. The conductor takes the minimum over all nodes as the
        next instant, and steps in a wave the nodes whose next_time() is that
        instant. The real-time loop sleeps until it (or until a notification).
        A pending write counts at its receive time.
        """
        times: list[Time] = [self._tick_time(p) for p in self._periodic]
        times += [d.due for d in self._deadlines.values() if d.due is not None]
        times += self._written.values()
        if self._wake is not None:
            times.append(self._wake)
        if not self._started:
            times.append(self.t0)
        return min(times, default=None)

    def written(self, port: str, t: Time) -> None:
        """Input `port` was written (received) at `t`.

        The conductor calls it for each reader a commit reaches (`Graph.fanout`);
        the real-time loop calls it for each input of a notified service, with
        t = now. Effects: an OnWrite port becomes pending (a port written twice
        before `take` stays one cause, at the earlier time); a Deadline on the
        port re-arms to t + timeout, also after it fired. Other ports: no effect.
        """
        if port in self._on_write:
            self._written.setdefault(port, t)
        if (d := self._deadlines.get(port)) is not None:
            d.due = t + d.timeout

    def wake_at(self, w: Time | None) -> None:
        """Set the pending WakeAt time to `w` (None: none), replacing the previous one.

        The conductor and the real-time loop call it after every commit, with
        `Commit.wake_at`.
        """
        self._wake = w

    def take(self, now: Time) -> Activation | None:
        """Consume every cause due at or before `now`; return them as one Activation, or None.

        The conductor calls it with now = the instant, once per wave; the
        real-time loop calls it with the clock reading after each wake-up.
        Effects: `Start` is taken once; each due `Every` moves to its next tick;
        each due `Deadline` disarms until the next write; due writes and the
        WakeAt are cleared. The activation's t is the latest due time taken.
        """
        causes: list[Cause] = []
        times: list[Time] = []
        if not self._started and self.t0 <= now:
            self._started = True
            causes.append(START)
            times.append(self.t0)
        for p in self._periodic:
            due = self._tick_time(p)
            if due > now:
                continue
            # Real time can wake after more than one period: skip the whole
            # periods in between (count them) and fire once, at the latest due tick.
            skipped = (now - due) // p.every.period
            p.k += skipped
            self.missed_ticks += skipped
            causes.append(Tick(p.every.name))
            times.append(self._tick_time(p))
            p.k += 1
        for port, d in self._deadlines.items():
            if d.due is not None and d.due <= now:
                causes.append(Missed(port))
                times.append(d.due)
                d.due = None
        for port, t in sorted(self._written.items()):
            if t <= now:
                causes.append(Wrote(port))
                times.append(t)
        self._written = {p: t for p, t in self._written.items() if t > now}
        if self._wake is not None and self._wake <= now:
            causes.append(WOKE)
            times.append(self._wake)
            self._wake = None
        if not causes:
            return None
        return Activation(max(times), frozenset(causes))

