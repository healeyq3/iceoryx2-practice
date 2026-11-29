"""One node process (one node per process, always).

    python -m larry.runtime.proc NAME --resolved build/x.json --prefix larry/123            # real time
    python -m larry.runtime.proc NAME --resolved build/x.json --prefix larry/123 --control R,W   # sim

The launcher (larry.runtime.launch) creates the iceoryx2 services first, then starts
one of these per node. Real time: the node runs its own loop on the
monotonic clock (larry.runtime.realtime) until SIGINT/SIGTERM. Sim: the conductor
drives it over the --control pipes (larry.runtime.remote); the process never reads a
clock.

--show prints the steps that write something. --record FILE records every
step (larry.record.recording; replay with larry.record.replay). --trace FILE appends one line
per step (repr of the step record), for tests that compare runs.
--import MODULE imports extra node kinds (test nodes).
"""

import argparse
import dataclasses
import importlib
import os
from pathlib import Path
from typing import Literal

from larry.core.clock import NS_PER_S, MonotonicClock
from larry.system.config import load_artifact
from larry.system.graph import Instance
from larry.runtime.runner import NodeRunner, OnStep, StepRecord, each_step
from larry.core.ports import EventIn, ReplyIn, RequestIn, StateIn, StreamIn
from larry.runtime.latency import request_prompt_timers
from larry.runtime.realtime import run_realtime
from larry.record.recording import Recorder
from larry.runtime.remote import serve
from larry.runtime.shutdown import Shutdown
from larry.runtime.transports.iox import IoxTransport
from larry.core.triggers import Deadline, OnWrite

type How = Literal["data", "event", "reply"]


def watched(instance: Instance) -> tuple[list[tuple[str, How]], dict[str, tuple[str, ...]]]:
    """The inputs a real-time node waits on (those its triggers name): (service, how) and service -> ports."""
    ports = {tr.port for tr in instance.triggers if isinstance(tr, (OnWrite, Deadline))}
    out: list[tuple[str, How]] = []
    ports_of: dict[str, tuple[str, ...]] = {}
    for port in sorted(ports):
        service = instance.service(port)
        match instance.inputs[port]:
            case EventIn():
                how: How = "event"
            case ReplyIn():
                how = "reply"
            case StreamIn() | StateIn() | RequestIn():
                how = "data"
        if service not in ports_of:
            out.append((service, how))
        ports_of[service] = (*ports_of.get(service, ()), port)
    return out, ports_of


def _produced(r: StepRecord) -> str:
    """The non-empty outputs of a step, as `port=value`."""
    shown: list[str] = []
    for f in dataclasses.fields(r.outputs):
        value: object = getattr(r.outputs, f.name)
        if value is not None and value != () and value != frozenset():
            shown.append(f"{f.name}={value!r}")
    return ", ".join(shown)


def printer(name: str, t0_ns: int) -> OnStep:
    """The --show hook: one line per step that writes something (time since t0_ns, causes, outputs)."""

    def show(r: StepRecord) -> None:
        produced = _produced(r)
        if produced:
            causes = ",".join(sorted(type(c).__name__.lower() for c in r.act.causes))
            print(f"{(r.act.t_ns - t0_ns) / NS_PER_S:9.3f}s  {name:18s} [{causes}] {produced}", flush=True)

    return show


def tracer(path: Path) -> OnStep:
    """The --trace hook: append `act | inputs | outputs` per step, so tests can compare two runs line by line."""
    f = path.open("a")

    def write(r: StepRecord) -> None:
        _ = f.write(f"{r.act!r} | {r.inputs!r} | {r.outputs!r}\n")
        f.flush()

    return write


def main() -> None:
    """Load the artifact, build this node's runner on iceoryx2, then run it.

    Sim (--control given): serve the conductor's commands (larry.runtime.remote.serve).
    Real time: install the signal handler and run `run_realtime` until shutdown.
    """
    parser = argparse.ArgumentParser(description="Run one node.")
    parser.add_argument("name")
    parser.add_argument("--resolved", type=Path, required=True)
    parser.add_argument("--prefix", required=True, help="iceoryx2 service name prefix (from the launcher)")
    parser.add_argument("--control", help="R,W pipe fds from the sim conductor")
    parser.add_argument("--trace", type=Path)
    parser.add_argument("--record", type=Path, help="record every step here (larry.record.recording)")
    parser.add_argument("--show", action="store_true", help="print this node's steps that write something")
    parser.add_argument("--import", dest="imports", action="append", default=[])
    args = parser.parse_args()
    for module in args.imports:
        _ = importlib.import_module(module)

    cfg = load_artifact(args.resolved)
    instance = cfg.graph.instance(args.name)
    transport = IoxTransport(instance.name, args.prefix)
    sim = args.control is not None
    shutdown = None if sim else Shutdown().install()
    clock = MonotonicClock()
    hooks: list[OnStep] = []
    if args.trace:
        hooks.append(tracer(args.trace))
    if args.record:
        hooks.append(Recorder(args.record, instance, cfg))
    if args.show:
        hooks.append(printer(instance.name, 0 if sim else clock.now_ns()))  # sim: t_ns is logical, from 0

    runner = NodeRunner(instance, transport, each_step(hooks))
    if shutdown is None:  # sim: the conductor owns time
        r, w = (int(fd) for fd in args.control.split(","))
        with os.fdopen(r, "r") as commands, os.fdopen(w, "w") as answers:
            serve(runner, commands, answers)
        return
    services, ports_of = watched(instance)
    request_prompt_timers()  # macOS timer coalescing: up to 5 ms late without it (larry.runtime.latency)
    stats = run_realtime(runner, transport.waiter(services, shutdown.fileno()), clock, shutdown, ports_of)
    print(f"{instance.name}: {stats.steps} steps, {stats.missed_ticks} missed ticks, max lag {stats.max_lag_ns / 1e6:.2f} ms", flush=True)


if __name__ == "__main__":
    main()
