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
    steps: int = 0
    missed_ticks: int = 0
    max_lag: Duration = 0


def run_realtime(
    runner: NodeRunner,
    waiter: AbstractWaiter,
    clock: AbstractClock,
    shutdown: Shutdown,
    ports_of: Mapping[str, tuple[str, ...]],
    *,
    stop: Callable[[RealTimeStats], bool] | None = None,
) -> RealTimeStats:
    """Run until shutdown (or until `stop(stats)` is true). `ports_of`: watched service -> input ports."""
    stats = RealTimeStats()
    runner.start()
    schedule = Schedule.of(runner.instance.node.triggers(), clock.now())
    while not shutdown.requested and not (stop is not None and stop(stats)):
        nxt = schedule.next_time()
        notified = waiter.wait(None if nxt is None else nxt - clock.now())
        now = clock.now()
        for service in sorted(notified):
            for port in ports_of[service]:
                schedule.written(port, now)
        act = schedule.take(now)
        if act is None:
            continue
        stats.max_lag = max(stats.max_lag, clock.now() - act.t)
        runner.step(act)
        schedule.wake_at(runner.commit().wake_at)
        stats.steps += 1
        stats.missed_ticks = schedule.missed_ticks
    return stats
