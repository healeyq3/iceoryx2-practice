"""Tiny launcher for the iceoryx2 pattern demos: run roles as separate processes.

Each demo calls `launch(__file__, [(role, delay_s), ...], run_s)`. Every role runs
in its own process (real IPC, ServiceType.Ipc). The launcher prints each line
with the role name, then sends SIGTERM to every role that is still running.
"""

import os
import signal
import subprocess
import sys
import threading
import time
from typing import IO


def launch(script: str, roles: list[tuple[str, float]], run_s: float, stop_first: dict[str, float] | None = None) -> None:
    """Start `roles` (name, start delay) of `script`; stop roles in `stop_first` early (name -> time)."""
    run_id = f"{os.getpid()}"
    t0_s = time.monotonic()
    procs: dict[str, subprocess.Popen[str]] = {}
    lock = threading.Lock()

    def pump(name: str, p: subprocess.Popen[str]) -> None:
        assert p.stdout is not None
        out: IO[str] = p.stdout  # typeshed says IO[Any]; text=True makes it str
        for line in out:
            with lock:
                print(f"{time.monotonic() - t0_s:6.3f}s  {name:9s} {line.rstrip()}", flush=True)

    threads: list[threading.Thread] = []
    pending = sorted(roles, key=lambda r: r[1])
    stops = sorted((stop_first or {}).items(), key=lambda s: s[1])
    while time.monotonic() - t0_s < run_s:
        now_s = time.monotonic() - t0_s
        while pending and pending[0][1] <= now_s:
            name, _ = pending.pop(0)
            p = subprocess.Popen(
                [sys.executable, "-u", script, name, run_id],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
            )
            procs[name] = p
            th = threading.Thread(target=pump, args=(name, p), daemon=True)
            th.start()
            threads.append(th)
        while stops and stops[0][1] <= now_s:
            name, _ = stops.pop(0)
            with lock:
                print(f"{now_s:6.3f}s  launcher  stopping {name} (SIGKILL: no clean shutdown)", flush=True)
            procs[name].send_signal(signal.SIGKILL)
        time.sleep(0.005)
    for p in procs.values():
        if p.poll() is None:
            p.send_signal(signal.SIGTERM)
    for p in procs.values():
        try:
            _ = p.wait(timeout=3)
        except subprocess.TimeoutExpired:
            p.kill()
    for th in threads:
        th.join(timeout=1)
