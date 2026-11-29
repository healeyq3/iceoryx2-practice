"""Ask the OS for prompt timer wakeups in a real-time node process (roadmap step 13).

macOS coalesces the timers of ordinary threads: a wait with a timeout returns
late by a leeway that grows with the timeout (measured on iceoryx2's WaitSet,
`select` and `time.sleep` alike: about 0.26 ms late for 1 ms, 2.2 ms for 10 ms,
4 to 5 ms for 50 ms and more). So a node on a 100 ms timer stepped up to 5 ms late.

`THREAD_LATENCY_QOS_POLICY` at tier 0 (the lowest-latency tier) bounds the
leeway at about 1.1 ms (measured: median 1.05 ms, max 1.11 ms for 10 to 100 ms
waits). It has no numeric parameters: the tier is the OS's own scale.
The leeway depends on the power state: on battery, macOS coalesces more
(measured: 5 to 10 ms late by default, about 2.0 ms with tier 0).

The Mach real-time policy (`THREAD_TIME_CONSTRAINT_POLICY`) does better (about
0.07 ms), but it needs a CPU budget per wakeup (computation and constraint),
which no node can state today. See docs/roadmap.md step 13.

Linux: the default timer slack is 50 µs; nothing is done there.
"""

import ctypes
import sys

THREAD_LATENCY_QOS_POLICY = 7
"""`thread_policy_set` flavor (mach/thread_policy.h)."""
LATENCY_QOS_TIER_0 = (0xFF << 16) | 1
"""The lowest-latency tier (mach/thread_policy.h: LATENCY_QOS_TIER_0)."""


def request_prompt_timers() -> None:
    """Put the calling thread in the lowest timer-latency tier (macOS); a no-op elsewhere.

    The real-time node process (larry.runtime.proc) calls it once, from the
    thread that runs `run_realtime`, before the loop. Raises OSError if the OS
    refuses.
    """
    if sys.platform != "darwin":
        return
    libc = ctypes.CDLL("/usr/lib/libSystem.B.dylib")
    libc.mach_thread_self.restype = ctypes.c_uint32
    tier = ctypes.c_int(LATENCY_QOS_TIER_0)
    rc: int = libc.thread_policy_set(libc.mach_thread_self(), THREAD_LATENCY_QOS_POLICY, ctypes.byref(tier), 1)
    if rc != 0:
        raise OSError(f"thread_policy_set(THREAD_LATENCY_QOS_POLICY, tier 0) failed: kern_return_t {rc}")
