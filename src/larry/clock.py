"""Clocks, periodic ticking, and shutdown.

Decision logic never reads a clock (docs/about-larry.md, R-N-03). The conductor and the
real-time loop get a
`AbstractClock` injected and pass the tick time `t` into the logic.

- `MonotonicClock`: real time (CLOCK_MONOTONIC), for normal runs.
- `ManualClock`: time moves only when told to. Tests and, later, sim/replay.
- `Shutdown`: owns SIGINT/SIGTERM. Clocks know nothing about signals.

Schedules (periods, deadlines, wakeups) are in larry.triggers: they take a time
and never read a clock themselves.
"""

import abc
import os
import select
import signal
import time
from dataclasses import dataclass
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


def seconds(s: float) -> Duration:
    """Seconds (a config value) -> nanoseconds."""
    return round(s * NS_PER_S)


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

    def fileno(self) -> int:
        """Readable when shutdown is requested (attach it to a WaitSet or select)."""
        return self._r

    def wait(self, timeout_s: float) -> bool:
        """Sleep up to `timeout_s` seconds. Return True if shutdown was requested."""
        if self._requested:
            return True
        ready, _, _ = select.select([self._r], [], [], max(timeout_s, 0.0))
        return bool(ready) or self._requested

    def _on_signal(self, _signum: int, _frame: FrameType | None, /) -> None:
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
        # the signal itself; the real-time loop decides what shutdown means.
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
