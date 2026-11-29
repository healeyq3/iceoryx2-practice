"""Clocks and shutdown.

Decision logic never reads a clock (docs/about-larry.md, R-N-03). The real-time
loop (larry.runtime.realtime) gets an `AbstractClock` injected and passes the
step time `t_ns` into the logic. The sim conductor (larry.runtime.sim) needs no
clock: its time is logical.

All times are integer nanoseconds, named `..._ns` (see below).

- `MonotonicClock`: real time (CLOCK_MONOTONIC), for normal runs.
- `ManualClock`: time moves only when told to. Tests and, later, sim/replay.
- `Shutdown`: owns SIGINT/SIGTERM. Clocks know nothing about signals.

Schedules (periods, deadlines, wakeups) are in larry.core.triggers: they take a time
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

from larry.core.abstract import Module

# Every time in the repo is an `int` of nanoseconds, and its name ends in `_ns`
# (`t_ns`, `period_ns`, `now_ns()`); seconds are `float` and end in `_s` (config
# params). Integer nanoseconds so step times compare exactly (bit-for-bit replay);
# floats would accumulate rounding error. The epoch is arbitrary but fixed per
# clock: in sim the conductor's t0_ns (usually 0); in real time CLOCK_MONOTONIC's
# (about the host's boot). Compare times only within one run.

NS_PER_S = 1_000_000_000
"""Nanoseconds per second."""


def ns_from_s(s: float) -> int:
    """Seconds (a config value, `..._s`) -> integer nanoseconds."""
    return round(s * NS_PER_S)


class AbstractClock(Module, abc.ABC):
    """A source of time. The epoch is arbitrary and fixed per instance."""

    __slots__ = ()

    @abc.abstractmethod
    def now_ns(self) -> int:
        """The current time of this clock, in nanoseconds since its epoch."""

    @abc.abstractmethod
    def sleep_until(self, t_ns: int) -> None:
        """Return at or after time `t_ns`. Return at once if `t_ns` is not in the future."""


@final
class Shutdown:
    """The process's shutdown request: SIGINT/SIGTERM become a flag plus a wakeup.

    One per process. The node process (`larry.runtime.proc`) creates and installs
    it in real-time mode. The real-time loop (`larry.runtime.realtime`) checks
    `requested` between steps; the WaitSet also watches `fileno()`.

    Uses the self-pipe trick: the signal handler writes one byte to a pipe, and
    `wait` sleeps in `select` on that pipe. So a sleep ends immediately on
    Ctrl+C, without raising inside the logic mid-step. Shutdown is only
    observed between steps.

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
        """True after a signal or a `request()`. Never resets."""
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
    the remaining time, recomputed from `now_ns()` on every call. Errors therefore
    do not accumulate across steps.
    """

    __slots__ = ("_shutdown",)

    def __init__(self, shutdown: Shutdown | None = None) -> None:
        # Optional: lets a sleep end early on Ctrl+C. The clock never inspects
        # the signal itself; the real-time loop decides what shutdown means.
        self._shutdown = shutdown

    @override
    def now_ns(self) -> int:
        """`time.monotonic_ns()`."""
        return time.monotonic_ns()

    @override
    def sleep_until(self, t_ns: int) -> None:
        """Sleep until `t_ns`, or until shutdown is requested (if a `Shutdown` was given)."""
        remaining_s = (t_ns - self.now_ns()) / NS_PER_S
        if remaining_s <= 0:
            return
        if self._shutdown is not None:
            self._shutdown.wait(remaining_s)
        else:
            time.sleep(remaining_s)


@final
@dataclass(slots=True)
class ManualClock(AbstractClock):
    """Time moves only when told to. `sleep_until(t_ns)` jumps to `t_ns` instantly.

    For tests: a test sets or advances `t_ns` by hand, so time is exact and no test waits.
    """

    t_ns: int = 0
    """The current time (ns). `now_ns()` returns it."""

    @override
    def now_ns(self) -> int:
        return self.t_ns

    @override
    def sleep_until(self, t_ns: int) -> None:
        if t_ns > self.t_ns:
            self.t_ns = t_ns

    def advance(self, dt_ns: int) -> None:
        """Move time forward by `dt_ns` nanoseconds."""
        self.t_ns += dt_ns
