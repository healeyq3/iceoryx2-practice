"""Pattern 4: one node, several triggers, and the *runner* owns time.

  uv run python examples/iox2/04_triggers_runner_owns_time.py

planner wakes on three things:
  (a) its period (200 ms): replan;
  (b) a "phase changed" notification from mission: replan at once;
  (c) shutdown: our own self-pipe, attached as a file descriptor.

Two versions of the same loop:
  waitset_owns_time   attach_interval(...): the WaitSet reads CLOCK_MONOTONIC itself.
                      Simple, but no clock can be injected: it cannot run in simulated time.
  runner_owns_time    no interval attachment. The runner keeps its own timer queue on an
                      injected clock and calls wait_and_process_with_timeout(next timer - now).
                      The WaitSet is then only "sleep until an fd is ready or the timeout".
                      In sim, the same timer queue runs on a ManualClock and no WaitSet is used.

Things to observe: both versions behave the same; the second one gives the step a scheduled
time t from our clock (not "now"), which is what replay and lockstep need.
"""

import os
import signal
import sys
import time
from collections.abc import Callable

import iceoryx2 as iox2
from _launch import launch

PERIOD_NS = 200_000_000


def name(run_id: str) -> iox2.ServiceName:
    return iox2.ServiceName.new(f"demo04/{run_id}/phase_changed")


def mission(run_id: str) -> None:
    node = iox2.NodeBuilder.new().create(iox2.ServiceType.Ipc)
    notifier = node.service_builder(name(run_id)).event().open_or_create().notifier_builder().create()
    for _ in range(3):
        node.wait(iox2.Duration.from_millis(330))
        _ = notifier.notify()
        print("phase changed")


def shutdown_pipe() -> tuple[int, Callable[[], bool]]:
    """Our Shutdown, reduced: signal -> one byte on a pipe. iceoryx2 never sees the signal."""
    r, w = os.pipe()
    os.set_blocking(w, False)
    requested = [False]

    def on_signal(_signum: int, _frame: object) -> None:
        requested[0] = True
        _ = os.write(w, b"x")

    _ = signal.signal(signal.SIGTERM, on_signal)
    _ = signal.signal(signal.SIGINT, on_signal)
    return r, lambda: requested[0]


def make_waitset(
    node: iox2.Node, run_id: str
) -> tuple[iox2.WaitSet, iox2.Listener, iox2.WaitSetGuard, iox2.FileDescriptor, iox2.WaitSetGuard, Callable[[], bool]]:
    listener = node.service_builder(name(run_id)).event().open_or_create().listener_builder().create()
    ws = iox2.WaitSetBuilder.new().signal_handling_mode(iox2.SignalHandlingMode.Disabled).create(iox2.ServiceType.Ipc)
    r, requested = shutdown_pipe()
    stop_fd = iox2.FileDescriptor.non_owning_new(r)
    return ws, listener, ws.attach_notification(listener), stop_fd, ws.attach_notification_fd(stop_fd), requested


def waitset_owns_time(run_id: str) -> None:
    node = iox2.NodeBuilder.new().signal_handling_mode(iox2.SignalHandlingMode.Disabled).create(iox2.ServiceType.Ipc)
    ws, listener, changed, _fd, stop, requested = make_waitset(node, run_id)
    tick = ws.attach_interval(iox2.Duration.from_nanos(PERIOD_NS))
    t0_ns = time.monotonic_ns()
    while not requested():
        fired, _ = ws.wait_and_process()
        now_s = (time.monotonic_ns() - t0_ns) / 1e9
        why: list[str] = []
        if any(a.has_event_from(changed) for a in fired):
            _ = listener.try_wait()
            why.append("phase changed")
        if any(a.has_event_from(tick) for a in fired):
            why.append("period")  # but which period? the WaitSet does not say; t = "now"
        if any(a.has_event_from(stop) for a in fired) or requested():
            print(f"t~{now_s:.3f} s  shutdown")
            break
        print(f"t~{now_s:.3f} s  replan ({', '.join(why)})")


def runner_owns_time(run_id: str) -> None:
    node = iox2.NodeBuilder.new().signal_handling_mode(iox2.SignalHandlingMode.Disabled).create(iox2.ServiceType.Ipc)
    ws, listener, changed, _fd, stop, requested = make_waitset(node, run_id)
    clock_ns = time.monotonic_ns  # injected; a sim runner would pass a ManualClock and skip the WaitSet
    t0_ns = clock_ns()
    next_tick_ns = t0_ns + PERIOD_NS  # our schedule: t0_ns + k * PERIOD_NS, no drift, k is known
    while not requested():
        timeout_ns = max(next_tick_ns - clock_ns(), 0)
        fired, _ = ws.wait_and_process_with_timeout(iox2.Duration.from_nanos(timeout_ns))
        if any(a.has_event_from(stop) for a in fired) or requested():
            print(f"t={(clock_ns() - t0_ns) / 1e9:.3f} s  shutdown")
            break
        if any(a.has_event_from(changed) for a in fired):
            _ = listener.try_wait()
            print(f"t={(clock_ns() - t0_ns) / 1e9:.3f} s  replan (phase changed)   t = arrival time")
        if clock_ns() >= next_tick_ns:
            print(f"t={(next_tick_ns - t0_ns) / 1e9:.3f} s  replan (period)          t = scheduled time")
            next_tick_ns += PERIOD_NS


if __name__ == "__main__":
    if len(sys.argv) == 3:
        {"mission": mission, "ws_time": waitset_owns_time, "our_time": runner_owns_time}[sys.argv[1]](sys.argv[2])
    else:
        which = sys.argv[1] if len(sys.argv) == 2 else "our_time"
        launch(__file__, [(which, 0.0), ("mission", 0.05)], run_s=1.3)
