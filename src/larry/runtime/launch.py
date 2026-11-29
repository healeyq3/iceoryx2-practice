"""Launch a configured system: services first, then one process per node.

    uv run larry real configs/larry.toml -O configs/sim.toml [--duration 30]
    uv run larry sim  configs/larry.toml -O configs/sim.toml --until 120
    uv run larry sim  configs/larry.toml -O configs/sim.toml --until 120 --local

Every mode does the same first steps:
1. resolve the config (base + overlays) and write the artifact the node processes load;
2. create every iceoryx2 service of the graph (larry.runtime.transports.iox.IoxServices);
3. start one node process per instance (larry.runtime.proc).

real:  each node runs its own real-time loop, and each `[links.X]` runs a UDP
       adapter process (larry.runtime.udp). The launcher owns no time; it
       waits for Ctrl+C (or --duration), then stops them all with SIGTERM.
sim:   the launcher is the conductor (larry.runtime.sim): it owns logical time and
       drives the node processes over pipes; data goes over iceoryx2.
--local: the whole graph in this process on the memory bus (a test harness,
       for quick runs; not how Larry runs).
A config with links runs in real time only: UDP has no logical time. In sim,
the fake.link nodes model the links instead (configs/sim.toml).
"""

import argparse
import importlib
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

from larry.core.clock import NS_PER_S
from larry.system.config import ConfigError, Resolved, load
from larry.runtime.runner import OnStep, StepRecord, each_step
from larry.runtime.proc import printer
from larry.record.recording import Recorder
from larry.runtime.remote import RemoteRunner
from larry.runtime.sim import AbstractNodeRunner, Conductor, local
from larry.runtime.transports.iox import IoxServices

BUILD = Path("build")


def write_artifact(cfg: Resolved, directory: Path = BUILD) -> Path:
    """Write the resolved config as JSON (named by its hash); every node process loads this file."""
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / f"launch-{cfg.hash}.json"
    _ = path.write_text(json.dumps(cfg.artifact(), indent=2, sort_keys=True) + "\n")
    return path


def node_argv(name: str, artifact: Path, prefix: str, imports: list[str], trace_dir: Path | None, record_dir: Path | None, show: bool) -> list[str]:
    """The larry.runtime.proc arguments for one node."""
    argv = [name, "--resolved", str(artifact), "--prefix", prefix, *(f"--import={m}" for m in imports)]
    if trace_dir is not None:
        argv += ["--trace", str(trace_dir / f"{name}.trace")]
    if record_dir is not None:
        argv += ["--record", str(record_dir / f"{name}.rec")]
    if show:
        argv.append("--show")
    return argv


def run_sim(cfg: Resolved, argv: dict[str, list[str]], prefix: str, until_ns: int) -> None:
    """Sim across processes: create the services, start one node process per instance, conduct until `until_ns`.

    `argv`: instance name -> its larry.runtime.proc arguments (`node_argv`). The node processes
    are always closed, even if a node fails.
    """
    services = IoxServices(cfg.graph, prefix)
    runners: dict[str, AbstractNodeRunner] = {}
    try:
        for inst in cfg.graph.instances:
            runners[inst.name] = RemoteRunner(inst.name, argv[inst.name])
        sim = Conductor(cfg.graph, runners)
        sim.run_until(until_ns)
        print(f"sim: done at t={sim.t_ns / NS_PER_S:.3f}s", flush=True)
    finally:
        for r in runners.values():
            r.close()
        del services


def run_real(cfg: Resolved, argv: dict[str, list[str]], link_argv: list[list[str]], prefix: str, duration_s: float | None) -> None:
    """Real time: create the services, start one node process per instance, and wait.

    The launcher owns no time here: each node runs its own loop. It waits until Ctrl+C,
    SIGTERM, `duration_s`, or a process exits; then it sends SIGTERM to every node
    and link adapter (kill after 5 s). `link_argv`: the larry.runtime.udp arguments, one per link.
    """
    services = IoxServices(cfg.graph, prefix)
    procs = [subprocess.Popen([sys.executable, "-m", "larry.runtime.proc", *argv[i.name]]) for i in cfg.graph.instances]
    procs += [subprocess.Popen([sys.executable, "-m", "larry.runtime.udp", *a]) for a in link_argv]
    stop = [False]

    def on_signal(_signum: int, _frame: object, /) -> None:
        stop[0] = True

    _ = signal.signal(signal.SIGINT, on_signal)
    _ = signal.signal(signal.SIGTERM, on_signal)
    t_end_ns = None if duration_s is None else time.monotonic() + duration_s
    # Poll: the launcher only watches for the end of the run; it does not touch the nodes' timing.
    while not stop[0] and (t_end_ns is None or time.monotonic() < t_end_ns) and all(p.poll() is None for p in procs):
        time.sleep(0.05)
    for p in procs:
        if p.poll() is None:
            p.send_signal(signal.SIGTERM)
    for p in procs:
        try:
            _ = p.wait(timeout=5)
        except subprocess.TimeoutExpired:
            p.kill()
    del services


def local_printer(nodes: set[str]) -> OnStep:
    """One printer per shown node, for the in-process harness."""
    printers: dict[str, OnStep] = {}

    def show(r: StepRecord) -> None:
        if r.node not in nodes:
            return
        if r.node not in printers:
            printers[r.node] = printer(r.node, 0)
        printers[r.node](r)

    return show


def local_recorder(cfg: Resolved, directory: Path) -> OnStep:
    """One recorder per node, for the in-process harness."""
    recorders = {i.name: Recorder(directory / f"{i.name}.rec", i, cfg) for i in cfg.graph.instances}

    def record(r: StepRecord) -> None:
        recorders[r.node](r)

    return record


def main(argv: list[str] | None = None) -> None:
    """`larry real` and `larry sim`: load the config, then run it in the chosen mode (the module docstring)."""
    parser = argparse.ArgumentParser(prog="larry", description="Launch Larry: services, then one process per node.")
    parser.add_argument("mode", choices=["real", "sim"])
    parser.add_argument("config", type=Path)
    parser.add_argument("-O", "--overlay", type=Path, action="append", default=[])
    parser.add_argument("--until", type=float, default=60.0, help="sim: run until this logical time (s)")
    parser.add_argument("--duration", type=float, help="real: stop after this many seconds")
    parser.add_argument("--local", action="store_true", help="sim: in this process, memory bus (test harness)")
    parser.add_argument("--trace-dir", type=Path, help="each node appends its step records to DIR/<node>.trace")
    parser.add_argument("--record", type=Path, metavar="DIR", help="each node records its steps to DIR/<node>.rec (larry.record.replay)")
    parser.add_argument("--import", dest="imports", action="append", default=[], help="extra node-kind modules")
    parser.add_argument("--show", action="append", default=[], metavar="NODE", help="print NODE's steps that write something (repeatable)")
    args = parser.parse_args(argv)

    for module in args.imports:
        _ = importlib.import_module(module)
    try:
        cfg = load(args.config, *args.overlay)
    except ConfigError as e:
        sys.exit(f"invalid config: {e}")
    print(f"config {cfg.hash}: {len(cfg.graph.instances)} nodes, {len(cfg.graph.services)} services", flush=True)

    until_ns = int(args.until * NS_PER_S)
    if args.mode == "sim" and cfg.graph.links:
        sys.exit(f"links {[ln.name for ln in cfg.graph.links]} run in real time only (UDP has no logical time); in sim, fake.link nodes model them")
    if args.mode == "sim" and args.local:
        hooks = [local_printer(set(args.show))]
        if args.record is not None:
            args.record.mkdir(parents=True, exist_ok=True)
            hooks.append(local_recorder(cfg, args.record))
        sim = local(cfg.graph, on_step=each_step(hooks))
        sim.run_until(until_ns)
        print(f"sim (local): done at t={sim.t_ns / NS_PER_S:.3f}s")
        return

    prefix = f"larry/{os.getpid()}"
    artifact = write_artifact(cfg)
    for d in (args.trace_dir, args.record):
        if d is not None:
            d.mkdir(parents=True, exist_ok=True)
    node_args = {
        i.name: node_argv(i.name, artifact, prefix, args.imports, args.trace_dir, args.record, i.name in args.show)
        for i in cfg.graph.instances
    }
    if args.mode == "sim":
        run_sim(cfg, node_args, prefix, until_ns)
    else:
        link_args = [[ln.name, "--resolved", str(artifact), "--prefix", prefix] for ln in cfg.graph.links]
        run_real(cfg, node_args, link_args, prefix, args.duration)

