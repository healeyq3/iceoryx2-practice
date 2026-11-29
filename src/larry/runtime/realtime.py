"""The real-time loop: one node, its own clock, the WaitSet as the only blocking call.

    loop:
        sleep until an input is notified, the next trigger time, or shutdown   (waiter)
        now = clock.now()
        every notified input: written at now        (the receive time: t of the write's reader)
        act = schedule.take(now)                    (None: woken for a Deadline re-arm only)
        step, then commit at once                   (no other node in this process to wait for)

The Schedule is the one the sim conductor uses (larry.core.triggers), so "due"
means the same in both. What differs is only where the times come from:
the clock here, the conductor in sim.

`lag` = clock.now() at the step minus act.t. For timer causes it shows how
late the loop ran; the largest value is kept in RealTimeStats.
"""

from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import final

from larry.core.clock import AbstractClock, Duration, Shutdown
from larry.runtime.runner import NodeRunner
from larry.runtime.transport import AbstractWaiter
from larry.core.triggers import Schedule


@final
@dataclass(slots=True)
class RealTimeStats:
    """What `run_realtime` reports when it returns (and passes to `stop` on each pass)."""

    steps: int = 0
    """Steps taken (one per activation)."""
    missed_ticks: int = 0
    """Timer ticks skipped because the loop was late by more than a period (from the Schedule)."""
    max_lag: Duration = 0
    """The largest clock.now() - act.t at a step: how late the loop ran, at worst."""


def run_realtime(
    runner: NodeRunner,
    waiter: AbstractWaiter,
    clock: AbstractClock,
    shutdown: Shutdown,
    ports_of: Mapping[str, tuple[str, ...]],
    *,
    stop: Callable[[RealTimeStats], bool] | None = None,
) -> RealTimeStats:
    """Run one node in real time, in this process, until shutdown (or until `stop(stats)` is true).

    Called by the node process (`larry.runtime.proc`) in real-time mode, once per process.
    t0 is `clock.now()` at the call: the Start activation and the timer phases count from it.

    Args:
        runner: the node, its state not yet started (`run_realtime` calls `runner.start()`).
        waiter: blocks on the iceoryx2 WaitSet; it watches the services in `ports_of` and the shutdown signal.
        clock: the source of t for every step (monotonic; the node never reads it).
        shutdown: set by the signal handler; checked once per pass.
        ports_of: watched service name -> the node's input ports on it that have an OnWrite or
            Deadline trigger. One service can feed more than one port (a client's RequestOut and ReplyIn).
        stop: tests use it to end the run after some steps.

    Returns:
        The stats of the run.
    """
    stats = RealTimeStats()
    runner.start()
    schedule = Schedule.of(runner.instance.node.triggers(), clock.now())
    while not shutdown.requested and not (stop is not None and stop(stats)):
        # Sleep until a watched input is notified, or the next timer or deadline is due.
        next_due = schedule.next_time()
        notified = waiter.wait(None if next_due is None else next_due - clock.now())
        now = clock.now()
        # A notified input counts as written at the receive time.
        for service in sorted(notified):
            for port in ports_of[service]:
                schedule.written(port, now)
        act = schedule.take(now)
        if act is None:  # woken early (a spurious wake, or a write that only re-armed a Deadline)
            continue
        stats.max_lag = max(stats.max_lag, clock.now() - act.t)
        runner.step(act)
        schedule.wake_at(runner.commit().wake_at)
        stats.steps += 1
        stats.missed_ticks = schedule.missed_ticks
    return stats
