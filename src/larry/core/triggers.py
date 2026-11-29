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

All causes due at one time give one Activation(t, causes).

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
    """Periodic: fires at t0 + offset + k * period, k = 0, 1, ..."""

    period: Duration
    name: str = "period"
    offset: Duration = 0

    def __post_init__(self) -> None:
        if self.period <= 0:
            raise ValueError(f"Every({self.name!r}): period must be positive, got {self.period}")
        if self.offset < 0:
            raise ValueError(f"Every({self.name!r}): offset must not be negative, got {self.offset}")


@final
@dataclass(frozen=True, slots=True)
class OnWrite:
    """Fires when input `port` is written."""

    port: str


@final
@dataclass(frozen=True, slots=True)
class Deadline:
    """Fires once if input `port` is not written for `timeout` (from t0, then from each write)."""

    port: str
    timeout: Duration

    def __post_init__(self) -> None:
        if self.timeout <= 0:
            raise ValueError(f"Deadline({self.port!r}): timeout must be positive, got {self.timeout}")


type Trigger = Every | OnWrite | Deadline
type Triggers = tuple[Trigger, ...]


# --- causes and activations ---------------------------------------------------------------


@final
@dataclass(frozen=True, slots=True)
class Start:
    """The node's first activation, at t0."""


@final
@dataclass(frozen=True, slots=True)
class Tick:
    name: str


@final
@dataclass(frozen=True, slots=True)
class Wrote:
    port: str


@final
@dataclass(frozen=True, slots=True)
class Missed:
    port: str


@final
@dataclass(frozen=True, slots=True)
class Woke:
    """The time from the node's WakeAt output came."""


type Cause = Start | Tick | Wrote | Missed | Woke

START: Final = Start()
WOKE: Final = Woke()


@final
@dataclass(frozen=True, slots=True, repr=False)
class Activation:
    """Why and when a node steps: the step's only view of time."""

    t: Time
    causes: frozenset[Cause]

    @override
    def __repr__(self) -> str:
        """Canonical: causes sorted (a frozenset's order changes from process to process)."""
        return f"Activation(t={self.t}, causes={{{', '.join(sorted(map(repr, self.causes)))}}})"

    @property
    def started(self) -> bool:
        return START in self.causes

    def ticked(self, name: str = "period") -> bool:
        return Tick(name) in self.causes

    def wrote(self, port: str) -> bool:
        return Wrote(port) in self.causes

    def missed(self, port: str) -> bool:
        return Missed(port) in self.causes

    @property
    def woke(self) -> bool:
        return WOKE in self.causes


# --- the time owner's side (conductor or real-time loop) ----------------------------------------------------------------------------


@final
@dataclass(slots=True)
class _Periodic:
    every: Every
    k: int = 0


@final
@dataclass(slots=True)
class _Deadline:
    timeout: Duration
    due: Time | None
    """None: fired, waiting for the next write to re-arm."""


@final
@dataclass(slots=True)
class Schedule:
    """One node's trigger state, kept by the conductor or the real-time loop. Mutable; never reads a clock.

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
    _periodic: list[_Periodic] = field(default_factory=list[_Periodic])
    _on_write: frozenset[str] = frozenset()
    _deadlines: dict[str, _Deadline] = field(default_factory=dict[str, _Deadline])
    _written: dict[str, Time] = field(default_factory=dict[str, Time])
    _wake: Time | None = None
    _started: bool = False
    missed_ticks: int = 0

    @staticmethod
    def of(triggers: Iterable[Trigger], t0: Time) -> "Schedule":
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
        return self.t0 + p.every.offset + p.k * p.every.period

    def next_time(self) -> Time | None:
        times: list[Time] = [self._tick_time(p) for p in self._periodic]
        times += [d.due for d in self._deadlines.values() if d.due is not None]
        times += self._written.values()
        if self._wake is not None:
            times.append(self._wake)
        if not self._started:
            times.append(self.t0)
        return min(times, default=None)

    def written(self, port: str, t: Time) -> None:
        if port in self._on_write:
            self._written.setdefault(port, t)
        if (d := self._deadlines.get(port)) is not None:
            d.due = t + d.timeout

    def wake_at(self, w: Time | None) -> None:
        self._wake = w

    def take(self, now: Time) -> Activation | None:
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
            late = (now - due) // p.every.period  # whole periods skipped (real time only)
            p.k += late
            self.missed_ticks += late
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

