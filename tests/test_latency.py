"""Prompt timer wakeups in real time (larry.runtime.latency; roadmap step 13)."""

import os
import statistics
import sys
import threading
import time

import iceoryx2 as iox2
import pytest

from larry.runtime.latency import request_prompt_timers

WAIT_NS = 50_000_000  # a 50 ms wait: macOS coalescing makes it about 4 ms late by default


def median_overshoot_ns(waits: int = 10) -> float:
    """The median time a WaitSet wait with a timeout returns after that timeout."""
    ws = iox2.WaitSetBuilder.new().signal_handling_mode(iox2.SignalHandlingMode.Disabled).create(iox2.ServiceType.Ipc)
    r, w = os.pipe()
    try:
        _guard = ws.attach_notification_fd(iox2.FileDescriptor.non_owning_new(r))
        late: list[int] = []
        for _ in range(waits):
            t = time.monotonic_ns()
            _ = ws.wait_and_process_with_timeout(iox2.Duration.from_nanos(WAIT_NS))
            late.append(time.monotonic_ns() - t - WAIT_NS)
        return statistics.median(late)
    finally:
        os.close(r)
        os.close(w)


@pytest.mark.skipif(sys.platform != "darwin", reason="macOS timer coalescing")
def test_the_lowest_latency_tier_bounds_how_late_a_timed_wait_returns() -> None:
    result: list[float] = []

    def run() -> None:  # a fresh thread: the policy is per thread, and the test runner's thread keeps its own
        before = median_overshoot_ns()
        request_prompt_timers()
        result.extend((before, median_overshoot_ns()))

    t = threading.Thread(target=run)
    t.start()
    t.join()
    before, after = result
    assert after < 2_000_000, f"median {after / 1e6:.2f} ms late with tier 0 (measured about 1.05 ms)"
    assert after < before, (before, after)
