"""Clocks, periodic ticking, and shutdown.

Decision logic never reads a clock (docs/about-larry.md, R-N-03). Runners get a
`AbstractClock` injected and pass the tick time `t` into the logic.

- `MonotonicClock`: real time (CLOCK_MONOTONIC), for normal runs.
- `ManualClock`: time moves only when told to. Tests and, later, sim/replay.
- `Shutdown`: owns SIGINT/SIGTERM. Clocks know nothing about signals.
- `Periodic`: fixed-rate tick schedule with explicit overrun accounting.
"""

import abc
import os
import select
import signal
import time
from dataclasses import dataclass, field
from types import FrameType
from typing import final, override

from larry.abstract import Module

# Explicit type alias (PEP 695). An alias is only a name: the type checker treats
# Time and int as the same type. Integer nanoseconds so tick times compare
# exactly (bit-for-bit replay); floats would accumulate rounding error.
type Time = int
"""Nanoseconds since the clock's epoch. The epoch is arbitrary but fixed per clock."""

type Duration = int
"""Nanoseconds."""

NS_PER_S = 1_000_000_000


class AbstractClock(Module, abc.ABC):
    """A source of time. The epoch is arbitrary and fixed per instance."""

    __slots__ = ()

    @abc.abstractmethod
    def now(self) -> Time: ...

    @abc.abstractmethod
    def sleep_until(self, t: Time) -> None:
        """Return at or after time `t`. Return at once if `t` is not in the future."""


@final
class Shutdown:
    """Turns SIGINT/SIGTERM into a flag plus a wakeup for anyone sleeping.

    Uses the self-pipe trick: the signal handler writes one byte to a pipe, and
    `wait` sleeps in `select` on that pipe. So a sleep ends immediately on
    Ctrl+C, without raising inside the logic mid-step. Shutdown is only
    observed between ticks.

    Create nodes with `iox2.SignalHandlingMode.Disabled` so iceoryx2 does not
    also consume the signal (its flag is read-and-clear: one owner only).
    """

    __slots__ = ("_r", "_w", "_requested")

    def __init__(self) -> None:
        self._r, self._w = os.pipe()
        os.set_blocking(self._w, False)
        self._requested = False

    def install(self) -> "Shutdown":
        """Install the handlers. Call from the main thread."""
        signal.signal(signal.SIGINT, self._on_signal)
        signal.signal(signal.SIGTERM, self._on_signal)
        return self

    def request(self) -> None:
        """Request shutdown programmatically (also used by the signal handler)."""
        self._requested = True
        try:
            os.write(self._w, b"x")
        except BlockingIOError:
            pass  # pipe already holds a wakeup byte

    @property
    def requested(self) -> bool:
        return self._requested

    def wait(self, timeout_s: float) -> bool:
        """Sleep up to `timeout_s` seconds. Return True if shutdown was requested."""
        if self._requested:
            return True
        ready, _, _ = select.select([self._r], [], [], max(timeout_s, 0.0))
        return bool(ready) or self._requested

    def _on_signal(self, signum: int, frame: FrameType | None) -> None:
        del signum, frame
        self.request()


@final
class MonotonicClock(AbstractClock):
    """Real time from CLOCK_MONOTONIC (unaffected by wall-clock jumps).

    Python has no portable absolute-deadline sleep, so `sleep_until` sleeps for
    the remaining time, recomputed from `now()` on every call. Errors therefore
    do not accumulate across ticks.
    """

    __slots__ = ("_shutdown",)

    def __init__(self, shutdown: Shutdown | None = None) -> None:
        # Optional: lets a sleep end early on Ctrl+C. The clock never inspects
        # the signal itself; the runner decides what shutdown means.
        self._shutdown = shutdown

    @override
    def now(self) -> Time:
        return time.monotonic_ns()

    @override
    def sleep_until(self, t: Time) -> None:
        remaining_s = (t - self.now()) / NS_PER_S
        if remaining_s <= 0:
            return
        if self._shutdown is not None:
            self._shutdown.wait(remaining_s)
        else:
            time.sleep(remaining_s)


@final
@dataclass(slots=True)
class ManualClock(AbstractClock):
    """Time moves only when told to. `sleep_until(t)` jumps to `t` instantly."""

    t: Time = 0

    @override
    def now(self) -> Time:
        return self.t

    @override
    def sleep_until(self, t: Time) -> None:
        if t > self.t:
            self.t = t

    def advance(self, dt: Duration) -> None:
        self.t += dt


@final
@dataclass(slots=True)
class Periodic:
    """Fixed-rate schedule: tick k is due at `start + k * period`.

    Deadlines come from the schedule, not from "now + period", so work time
    never shifts later ticks (no drift).

    Overrun policy (a real system wants to know when it misses deadlines):
    - late by less than one period: run the tick at once, count it in `late`;
    - late by a whole period or more: skip those ticks (no catch-up burst),
      count them in `missed`, then run the newest one at once.
    The returned tick time is always the *scheduled* time, never "now".
    """

    clock: AbstractClock
    period: Duration
    start: Time = field(default=-1)
    k: int = 0
    late: int = 0
    missed: int = 0

    def __post_init__(self) -> None:
        if self.period <= 0:
            raise ValueError("period must be positive")
        if self.start < 0:
            self.start = self.clock.now()

    @property
    def deadline(self) -> Time:
        """Due time of the current tick k."""
        return self.start + self.k * self.period

    def wait_next(self) -> Time:
        """Advance to the next tick, sleep until it is due, and return its time."""
        self.k += 1
        now = self.clock.now()
        if now > self.deadline:
            skipped = (now - self.deadline) // self.period
            self.k += skipped
            self.missed += skipped
            self.late += 1
            return self.deadline
        self.clock.sleep_until(self.deadline)
        return self.deadline
