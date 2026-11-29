import threading
import time

from larry.core.clock import NS_PER_S, MonotonicClock, Shutdown


def test_shutdown_wakes_monotonic_sleep() -> None:
    shutdown = Shutdown()
    clock = MonotonicClock(shutdown)
    threading.Timer(0.05, shutdown.request).start()
    t0_ns = time.monotonic()
    clock.sleep_until(clock.now_ns() + 5 * NS_PER_S)
    assert time.monotonic() - t0_ns < 1.0
    assert shutdown.requested



def test_shutdown_fd_becomes_readable() -> None:
    import select

    shutdown = Shutdown()
    assert select.select([shutdown.fileno()], [], [], 0)[0] == []
    shutdown.request()
    assert select.select([shutdown.fileno()], [], [], 0)[0] == [shutdown.fileno()]
