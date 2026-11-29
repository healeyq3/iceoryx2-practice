"""Run Larry's nodes from a configuration. The same node code runs in every
mode; only the runner, clock, and transport change.

  # development: read TOML directly (base + overlays)
  uv run python -m larry.run node emergency_brake   --config configs/larry.toml
  uv run python -m larry.run node ultrasonic_sensor --config configs/larry.toml
  uv run python -m larry.run lockstep --config configs/larry.toml --transport memory

  # several nodes in one process, real time (lockstep among themselves):
  uv run python -m larry.run group ultrasonic_sensor control_unit cu_link -O configs/sim_mavlink.toml

  # free-running, one process per node (or per --group), real IPC (Ctrl+C stops all):
  uv run python -m larry.run launch -O configs/sim.toml --seconds 12 --show emergency_brake

  # deployment: a resolved artifact from `python -m larry.config check ... -o build/larry.json`
  uv run python -m larry.run node emergency_brake --resolved build/larry.json

--transport overrides [run].transport.

Link services ([links] in config, docs/bridges.md) carry MAVLink frames. In
`node`, `group` and `launch` they go over UDP; in `lockstep` they stay on the
in-process transport, so a whole multi-computer system runs deterministically
in one process. Either way the seeded loss emulation applies.
"""

import argparse
import signal
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path
from typing import Any

from larry.clock import NS_PER_S, ManualClock, MonotonicClock, Shutdown
from larry.config import ConfigError, Resolved, load, load_artifact
from larry.messages import MavlinkFrame
from larry.ports import AbstractTransport
from larry.runtime import TickRecord, run_lockstep, run_node

DEFAULT_CONFIG = Path("configs/larry.toml")

type MakeTransport = Callable[[str], AbstractTransport]


def _show(value: Any) -> str:
    if isinstance(value, MavlinkFrame):
        from larry.mavlink.codec import frame_bytes, decode

        msg = decode(frame_bytes(value))
        return f"<{msg.get_type() if msg is not None else 'bad frame'}>"
    return repr(value)


def _shown(show: set[str], node: str, port: str) -> bool:
    """`--show NODE` shows all of a node's ports; `--show NODE.PORT` one port. Nothing given: all."""
    return not show or node in show or f"{node}.{port}" in show


def print_record(r: TickRecord, t0: int = 0, show: set[str] = set()) -> None:
    produced = {k: v for k, v in vars(r.outputs).items() if v and _shown(show, r.node, k)}
    if produced:
        shown = ", ".join(f"{k}=[{', '.join(_show(x) for x in v)}]" for k, v in produced.items())
        print(f"k={r.k:3d}  t={(r.t - t0) / NS_PER_S:6.2f}s  {r.node:18s} {shown}", flush=True)


def lockstep_transports(kind: str) -> MakeTransport:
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


def process_transports(kind: str) -> MakeTransport:
    """Real IPC between processes."""
    if kind == "zmq":
        from larry.transports.zeromq import DEFAULT_DIR, Network

        return Network(DEFAULT_DIR).transport
    if kind == "memory":
        raise SystemExit("transport 'memory' only works in lockstep mode (one process)")
    from larry.transports.iox import IoxTransport

    return IoxTransport


def with_links(cfg: Resolved, make: MakeTransport, *, udp: bool) -> MakeTransport:
    """Add the config's links: over UDP (udp=True) or on `make`'s transport, with seeded loss."""
    if not cfg.links:
        return make
    from larry.transports.link import Loss, Lossy, Routed

    losses = {name: Loss(link.loss, link.seed) for name, link in cfg.links.items()}
    if not udp:
        return lambda name: Lossy(make(name), losses)
    from larry.transports.udp import UdpLink

    addresses = {name: (link.host, link.port) for name, link in cfg.links.items()}
    return lambda name: Lossy(Routed(make(name), dict.fromkeys(addresses, UdpLink(addresses))), losses)


def launch(args: argparse.Namespace, cfg: Resolved, transport_kind: str) -> int:
    """Start one process per instance (or per --group); stop them all on Ctrl+C
    or after --seconds. Returns the worst child exit code. A runner concern:
    the nodes themselves never see the wall clock."""
    source = ["--resolved", str(args.resolved)] if args.resolved else ["--config", str(args.config)]
    source += [a for o in args.overlay for a in ("-O", str(o))]
    groups: list[list[str]] = [g.split(",") for g in args.group]
    grouped = {n for g in groups for n in g}
    known = {i.name for i in cfg.graph.instances}
    if unknown := sorted((grouped | set(args.exclude)) - known):
        raise SystemExit(f"unknown instances {unknown}; have {sorted(known)}")
    units = groups + [[i.name] for i in cfg.graph.instances if i.name not in grouped and i.name not in args.exclude]
    children: list[subprocess.Popen[bytes]] = []
    for names in units:
        shown = {s.split(".")[0] for s in args.show}
        quiet = ["--quiet"] if args.show and not set(names) & shown else []
        mode = ["node", *names] if len(names) == 1 else ["group", *names]
        show = [a for s in args.show for a in ("--show", s)]
        cmd = [sys.executable, "-m", "larry.run", *mode, *source, "--transport", transport_kind, *quiet, *show]
        children.append(subprocess.Popen(cmd))
    shutdown = Shutdown().install()
    while not shutdown.wait(args.seconds if args.seconds is not None else 3600.0) and args.seconds is None:
        pass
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
    p_group = sub.add_parser("group", parents=[common], help="several nodes in one process, real time")
    p_group.add_argument("names", nargs="+")
    p_group.add_argument("--quiet", action="store_true", help="do not print tick records")
    for p in (p_node, p_group):
        p.add_argument("--show", action="append", default=[], metavar="NODE[.PORT]", help="print only these nodes or ports")
    p_lock = sub.add_parser("lockstep", parents=[common], help="all nodes, one process, simulated time")
    p_lock.add_argument("--ticks", type=int, default=100)
    p_lock.add_argument("--show", action="append", default=[], metavar="NODE[.PORT]", help="print only these nodes or ports (repeatable)")
    p_launch = sub.add_parser("launch", parents=[common], help="all nodes, one process each, real time")
    p_launch.add_argument("--seconds", type=float, help="stop after this long (default: on Ctrl+C)")
    p_launch.add_argument("--show", action="append", default=[], metavar="NODE[.PORT]", help="print only these nodes or ports (repeatable)")
    p_launch.add_argument("--group", action="append", default=[], metavar="A,B,C", help="run these nodes in one process")
    p_launch.add_argument("--exclude", action="append", default=[], metavar="NAME", help="do not start this node")
    args = parser.parse_args()

    cfg = load_config(args)
    transport_kind = args.transport or cfg.run.transport
    print(f"config {cfg.hash} from {', '.join(cfg.sources) or '(artifact)'}; transport={transport_kind}", flush=True)

    if args.mode in ("node", "group"):
        try:
            instances = [cfg.graph.instance(n) for n in ([args.name] if args.mode == "node" else args.names)]
        except KeyError as e:
            raise SystemExit(str(e)) from e
        shutdown = Shutdown().install()
        clock = MonotonicClock(shutdown)
        t0 = clock.now()
        make = with_links(cfg, process_transports(transport_kind), udp=True)
        on_tick = None if args.quiet else (lambda r: print_record(r, t0, set(args.show)))
        if args.mode == "group":
            pairs = [(i, make(i.name)) for i in instances]
            run_lockstep(pairs, clock, cfg.run.period_ns, None, on_tick=on_tick, shutdown=shutdown)
            print(f"exit {','.join(args.names)}", flush=True)
        else:
            [instance] = instances
            schedule = run_node(instance, make(instance.name), clock, cfg.run.period_ns, shutdown, on_tick=on_tick)
            print(f"exit {instance.name}: {schedule.late} late, {schedule.missed} missed", flush=True)
    elif args.mode == "launch":
        if transport_kind == "memory":
            raise SystemExit("transport 'memory' only works in lockstep mode (one process)")
        raise SystemExit(launch(args, cfg, transport_kind))
    else:
        make = with_links(cfg, lockstep_transports(transport_kind), udp=False)
        instances = [(i, make(i.name)) for i in cfg.graph.instances]
        show = set(args.show)
        run_lockstep(
            instances, ManualClock(), cfg.run.period_ns, args.ticks,
            on_tick=lambda r: print_record(r, show=show),
        )  # fmt: skip


if __name__ == "__main__":
    main()
