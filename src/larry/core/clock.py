"""Clocks: where real-time code gets the time.

Decision logic never reads a clock (docs/about-larry.md, R-N-03). The real-time
loop (larry.runtime.realtime) gets an `AbstractClock` injected and passes the
step time `t_ns` into the logic. The sim conductor (larry.runtime.sim) needs no
clock: its time is logical.

All times are integer nanoseconds, named `..._ns` (see below).

- `MonotonicClock`: real time (CLOCK_MONOTONIC), for normal runs.

A clock only reads the time; it never sleeps. The real-time loop sleeps in the
WaitSet (larry.runtime.transports.iox), which also wakes on shutdown
(larry.runtime.shutdown).

Schedules (periods, deadlines, wakeups) are in larry.core.triggers: they take a time
and never read a clock themselves.
"""

import abc
import time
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


@final
class MonotonicClock(AbstractClock):
    """Real time from CLOCK_MONOTONIC (unaffected by wall-clock jumps)."""

    __slots__ = ()

    @override
    def now_ns(self) -> int:
        """`time.monotonic_ns()`."""
        return time.monotonic_ns()
