"""Run Larry's nodes from a configuration. The same node code runs in every
mode; only the runner, clock, and transport change.

  # development: read TOML directly (base + overlays)
  uv run python -m larry.run node emergency_brake   --config configs/larry.toml
  uv run python -m larry.run node ultrasonic_sensor --config configs/larry.toml
  uv run python -m larry.run lockstep --config configs/larry.toml --transport memory

  # free-running, one process per node, real IPC (Ctrl+C stops all):
  uv run python -m larry.run launch -O configs/sim.toml --seconds 12 --show emergency_brake

  # deployment: a resolved artifact from `python -m larry.config check ... -o build/larry.json`
  uv run python -m larry.run node emergency_brake --resolved build/larry.json

--transport overrides [run].transport.
"""

import argparse
import signal
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path

from larry.clock import NS_PER_S, ManualClock, MonotonicClock, Shutdown
from larry.config import ConfigError, Resolved, load, load_artifact
from larry.ports import AbstractTransport
from larry.runtime import TickRecord, run_lockstep, run_node

DEFAULT_CONFIG = Path("configs/larry.toml")


def print_record(r: TickRecord, t0: int = 0) -> None:
    produced = {k: v for k, v in vars(r.outputs).items() if v}
    if produced:
        shown = ", ".join(f"{k}={list(v)}" for k, v in produced.items())
        print(f"k={r.k:3d}  t={(r.t - t0) / NS_PER_S:6.2f}s  {r.node:18s} {shown}", flush=True)


def lockstep_transports(kind: str) -> Callable[[str], AbstractTransport]:
    """One process: every node's transport must reach the others."""
    if kind == "memory":
        from larry.transports.memory import Bus

        return Bus().transport
    if kind == "zmq":
        from larry.transports.zeromq import Network

        return Network(lockstep=True).transport
    import iceoryx2 as iox2

    from larry.transports.iox import IoxTransport

    return lambda name: IoxTransport(name, iox2.ServiceType.Local)


def process_transport(kind: str, node_name: str) -> AbstractTransport:
    """One node per process: real IPC."""
    if kind == "zmq":
        from larry.transports.zeromq import DEFAULT_DIR, Network

        return Network(DEFAULT_DIR).transport(node_name)
    if kind == "memory":
        raise SystemExit("transport 'memory' only works in lockstep mode (one process)")
    from larry.transports.iox import IoxTransport

    return IoxTransport(node_name)


def launch(args: argparse.Namespace, cfg: Resolved, transport_kind: str) -> int:
    """Start one `node` process per instance; stop them all on Ctrl+C or after
    --seconds. Returns the worst child exit code. A runner concern: the nodes
    themselves never see the wall clock."""
    source = ["--resolved", str(args.resolved)] if args.resolved else ["--config", str(args.config)]
    source += [a for o in args.overlay for a in ("-O", str(o))]
    children: list[subprocess.Popen[bytes]] = []
    for inst in cfg.graph.instances:
        quiet = ["--quiet"] if args.show and inst.name not in args.show else []
        cmd = [sys.executable, "-m", "larry.run", "node", inst.name, *source, "--transport", transport_kind, *quiet]
        children.append(subprocess.Popen(cmd))
    shutdown = Shutdown().install()
    shutdown.wait(args.seconds if args.seconds is not None else float("inf"))
    for child in children:
        child.send_signal(signal.SIGTERM)
    return max(abs(child.wait()) for child in children)


def load_config(args: argparse.Namespace) -> Resolved:
    try:
        if args.resolved is not None:
            return load_artifact(args.resolved)
        return load(args.config, *args.overlay)
    except ConfigError as e:
        raise SystemExit(f"invalid config: {e}") from e


def main() -> None:
    common = argparse.ArgumentParser(add_help=False)
    source = common.add_mutually_exclusive_group()
    source.add_argument("--config", type=Path, default=DEFAULT_CONFIG, help="base TOML (default: %(default)s)")
    source.add_argument("--resolved", type=Path, help="resolved artifact from `larry.config check -o`")
    common.add_argument("-O", "--overlay", type=Path, action="append", default=[], help="overlay TOML (repeatable)")
    common.add_argument("--transport", choices=["iceoryx2", "zmq", "memory"], help="override [run].transport")

    parser = argparse.ArgumentParser(description="Run Larry's nodes.")
    sub = parser.add_subparsers(dest="mode", required=True)
    p_node = sub.add_parser("node", parents=[common], help="one node, real time")
    p_node.add_argument("name")
    p_node.add_argument("--quiet", action="store_true", help="do not print tick records")
    p_lock = sub.add_parser("lockstep", parents=[common], help="all nodes, one process, simulated time")
    p_lock.add_argument("--ticks", type=int, default=100)
    p_lock.add_argument("--show", action="append", default=[], help="print only these nodes (repeatable)")
    p_launch = sub.add_parser("launch", parents=[common], help="all nodes, one process each, real time")
    p_launch.add_argument("--seconds", type=float, help="stop after this long (default: on Ctrl+C)")
    p_launch.add_argument("--show", action="append", default=[], help="print only these nodes (repeatable)")
    args = parser.parse_args()

    cfg = load_config(args)
    transport_kind = args.transport or cfg.run.transport
    print(f"config {cfg.hash} from {', '.join(cfg.sources) or '(artifact)'}; transport={transport_kind}", flush=True)

    if args.mode == "node":
        try:
            instance = cfg.graph.instance(args.name)
        except KeyError as e:
            raise SystemExit(str(e)) from e
        shutdown = Shutdown().install()
        clock = MonotonicClock(shutdown)
        t0 = clock.now()
        transport = process_transport(transport_kind, instance.name)
        on_tick = None if args.quiet else (lambda r: print_record(r, t0))
        schedule = run_node(instance, transport, clock, cfg.run.period_ns, shutdown, on_tick=on_tick)
        print(f"exit {instance.name}: {schedule.late} late, {schedule.missed} missed", flush=True)
    elif args.mode == "launch":
        if transport_kind == "memory":
            raise SystemExit("transport 'memory' only works in lockstep mode (one process)")
        raise SystemExit(launch(args, cfg, transport_kind))
    else:
        make = lockstep_transports(transport_kind)
        instances = [(i, make(i.name)) for i in cfg.graph.instances]
        show = set(args.show)
        run_lockstep(
            instances, ManualClock(), cfg.run.period_ns, args.ticks,
            on_tick=lambda r: print_record(r) if not show or r.node in show else None,
        )


if __name__ == "__main__":
    main()
