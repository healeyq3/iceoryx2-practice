"""Prompt timer wakeups in real time (larry.runtime.latency; roadmap step 13)."""

import os
import statistics
import sys
import threading
import time

import iceoryx2 as iox2
import pytest

from larry.runtime.latency import request_prompt_timers

WAIT_NS = 50_000_000  # a 50 ms wait: macOS coalescing makes it 4 to 10 ms late by default


def median_overshoot_ns(waits: int = 10) -> float:
    """The median time a WaitSet wait with a timeout returns after that timeout."""
    ws = iox2.WaitSetBuilder.new().signal_handling_mode(iox2.SignalHandlingMode.Disabled).create(iox2.ServiceType.Ipc)
    r, w = os.pipe()
    try:
        _guard = ws.attach_notification_fd(iox2.FileDescriptor.non_owning_new(r))
        late: list[int] = []
        for _ in range(waits):
            t_ns = time.monotonic_ns()
            _ = ws.wait_and_process_with_timeout(iox2.Duration.from_nanos(WAIT_NS))
            late.append(time.monotonic_ns() - t_ns - WAIT_NS)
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

    thread = threading.Thread(target=run)
    thread.start()
    thread.join()
    before, after = result
    # How late depends on the power state (macOS coalesces more on battery), so the
    # check is relative. Measured: on AC 4 -> 1.05 ms, on battery 10 -> 2.0 ms.
    assert after <= before / 2, f"median {before / 1e6:.2f} ms late by default, {after / 1e6:.2f} ms with tier 0"
