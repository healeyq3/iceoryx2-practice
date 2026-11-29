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

  # lockstep across processes (larry.cosim): the external runner starts one process
  # per node (or per --group) and grants ticks; same trace as `lockstep`:
  uv run python -m larry.run cosim -O configs/sim_mavlink.toml --ticks 250 --group ultrasonic_sensor,control_unit,cu_link

  # deployment: a resolved artifact from `python -m larry.config check ... -o build/larry.json`
  uv run python -m larry.run node emergency_brake --resolved build/larry.json

  # recording (larry.recording, docs/recording.md) in every mode: --record DIR, one MCAP file per process;
  # replay (larry.replay): every node from its own inputs, or a live subgraph, checked bit for bit;
  # with -O/--set, a what-if: the first divergence from the recording
  uv run python -m larry.run launch -O configs/sim.toml --seconds 15 --group mission,planner,obstacle_fusion,emergency_brake --record build/rec
  uv run python -m larry.run replay build/rec
  uv run python -m larry.run replay build/rec --live mission,planner,obstacle_fusion,emergency_brake
  uv run python -m larry.run replay build/rec --set nodes.emergency_brake.params.threshold_m=4.0

--transport overrides [run].transport.

Link services ([links] in config, docs/bridges.md) carry MAVLink frames. In
`node`, `group` and `launch` they go over UDP; in `lockstep` they stay on the
in-process transport, so a whole multi-computer system runs deterministically
in one process; in `cosim` they go over UDP with end-of-tick markers. Always
the seeded loss emulation applies.
"""

import argparse
import contextlib
import os
import secrets
import shlex
import shutil
import signal
import subprocess
import sys
import tempfile
import tomllib
from collections.abc import Callable, Iterator, Mapping
from pathlib import Path
from typing import Any

from larry.clock import NS_PER_S, ManualClock, MonotonicClock, Shutdown
from larry.config import ConfigError, Resolved, load, load_artifact
from larry.messages import MavlinkFrame
from larry.ports import AbstractTransport
from larry.runtime import LocalTicks, OnTick, TickRecord, run_lockstep, run_node, run_ticks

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


type Addresses = Mapping[str, tuple[str, int]]
type MakeLink = Callable[[Addresses], AbstractTransport]


def udp_link(addresses: Addresses) -> AbstractTransport:
    from larry.transports.udp import UdpLink

    return UdpLink(addresses)


def with_links(cfg: Resolved, make: MakeTransport, link: MakeLink | None) -> MakeTransport:
    """Add the config's links, with seeded loss: each node's link services go to its
    own `link(addresses)` transport (e.g. `udp_link`), or, with `link=None`, stay on `make`'s."""
    if not cfg.links:
        return make
    from larry.transports.link import Loss, Lossy, Routed

    losses = {name: Loss(lk.loss, lk.seed) for name, lk in cfg.links.items()}
    if link is None:
        return lambda name: Lossy(make(name), losses)
    addresses = {name: (lk.host, lk.port) for name, lk in cfg.links.items()}
    return lambda name: Lossy(Routed(make(name), dict.fromkeys(addresses, link(addresses))), losses)


def units(cfg: Resolved, groups: list[str], exclude: list[str]) -> list[list[str]]:
    """Processes: each `A,B,C` group is one, and every other instance not excluded is one."""
    grouped: list[list[str]] = [g.split(",") for g in groups]
    flat = [n for g in grouped for n in g]
    known = {i.name for i in cfg.graph.instances}
    if unknown := sorted((set(flat) | set(exclude)) - known):
        raise SystemExit(f"unknown instances {unknown}; have {sorted(known)}")
    if twice := sorted({n for n in flat if flat.count(n) > 1}):
        raise SystemExit(f"instances in more than one group: {twice}")
    return grouped + [[i.name] for i in cfg.graph.instances if i.name not in flat and i.name not in exclude]


def source_args(args: argparse.Namespace) -> list[str]:
    """The config arguments of this command, for a child process."""
    source = ["--resolved", str(args.resolved)] if args.resolved else ["--config", str(args.config)]
    return source + [a for o in args.overlay for a in ("-O", str(o))]


def launch(args: argparse.Namespace, cfg: Resolved, transport_kind: str) -> int:
    """Start one process per instance (or per --group); stop them all on Ctrl+C
    or after --seconds. Returns the worst child exit code. A runner concern:
    the nodes themselves never see the wall clock."""
    source = source_args(args)
    record = record_args(args, "launch")
    children: list[subprocess.Popen[bytes]] = []
    for names in units(cfg, args.group, args.exclude):
        shown = {s.split(".")[0] for s in args.show}
        quiet = ["--quiet"] if args.show and not set(names) & shown else []
        mode = ["node", *names] if len(names) == 1 else ["group", *names]
        show = [a for s in args.show for a in ("--show", s)]
        cmd = [sys.executable, "-m", "larry.run", *mode, *source, "--transport", transport_kind, *quiet, *show]
        children.append(subprocess.Popen(cmd + record))
    shutdown = Shutdown().install()
    while not shutdown.wait(args.seconds if args.seconds is not None else 3600.0) and args.seconds is None:
        pass
    for child in children:
        child.send_signal(signal.SIGTERM)
    return max(abs(child.wait()) for child in children)


def cosim_transports(cfg: Resolved, namespace: str, timeout_s: float) -> MakeTransport:
    """Lockstep across processes: iceoryx2 IPC on the bus, UDP on the links; both with end-of-tick markers."""
    from larry.transports.iox import IoxLockstepTransport
    from larry.transports.udp import LockstepUdpLink

    def link(addresses: Addresses) -> AbstractTransport:
        return LockstepUdpLink(addresses, timeout_s=timeout_s)

    return with_links(cfg, lambda name: IoxLockstepTransport(name, namespace, timeout_s=timeout_s), link)


def member(args: argparse.Namespace, cfg: Resolved) -> int:
    """One process of a lockstep run across processes: its nodes, on the runner's ticks."""
    from larry.cosim import GrantedTicks
    from larry.trace import encode

    try:
        instances = [cfg.graph.instance(n) for n in args.names]
    except KeyError as e:
        raise SystemExit(str(e)) from e
    # Twice the runner's timeouts: when something hangs, the runner reports first, naming the process.
    ticks = GrantedTicks(args.runner, ",".join(args.names), timeout_s=2 * args.timeout, start_timeout_s=2 * args.start_timeout)
    try:
        make = cosim_transports(cfg, args.namespace, args.timeout)
        with open(args.trace, "w") as out, recording(args, cfg, args.names, "cosim") as record:

            def write_trace(r: TickRecord) -> None:
                _ = out.write(encode(r) + "\n")

            run_ticks([(i, make(i.name)) for i in instances], ManualClock(), ticks, on_tick=hooks(write_trace, record))
        return 0
    except Exception as e:  # report to the runner, then exit with one line, not a traceback
        ticks.fail(f"{type(e).__name__}: {e}")
        raise SystemExit(f"member {ticks.name}: {type(e).__name__}: {e}") from e
    finally:
        ticks.close()


def cosim(args: argparse.Namespace, cfg: Resolved) -> int:
    """The external runner: start one process per unit (--group), grant --ticks ticks, then
    print the merged trace. It owns time only; the processes' data never passes through it."""
    from larry.cosim import CosimError, Runner
    from larry import trace

    names = [",".join(u) for u in units(cfg, args.group + args.external, [])]
    external = set(args.external)
    run_id = f"larry-cosim-{os.getpid()}-{secrets.token_hex(3)}"
    trace_dir = Path(tempfile.mkdtemp(prefix=f"{run_id}-"))
    record = record_args(args, "cosim", run_id)
    runner = Runner(args.bind, timeout_s=args.timeout, start_timeout_s=args.start_timeout)
    children: dict[str, subprocess.Popen[bytes]] = {}

    def command(name: str) -> list[str]:
        return [
            sys.executable, "-m", "larry.run", "member", *name.split(","), *source_args(args),
            "--runner", runner.endpoint, "--namespace", f"{run_id}/", "--trace", str(trace_dir / f"{name}.jsonl"),
            "--timeout", str(args.timeout), "--start-timeout", str(args.start_timeout), *record,
        ]  # fmt: skip

    try:
        for name in names:
            if name in external:
                print(f"start by hand: {shlex.join(command(name))}", flush=True)
            else:
                children[name] = subprocess.Popen(command(name), stdout=subprocess.DEVNULL)
        exited = lambda: {n: c for n, p in children.items() if (c := p.poll()) is not None}  # noqa: E731
        ran = runner.run(names, LocalTicks(0, cfg.run.period_ns, args.ticks), exited)
    except CosimError as e:
        print(f"cosim: {e}", file=sys.stderr, flush=True)
        _stop(children, 0.0)
        return 1
    finally:
        _stop(children, args.timeout)  # after `stop` the processes exit by themselves
        runner.close()
    records = trace.merge((trace.read(trace_dir / f"{n}.jsonl", cfg.graph) for n in names), cfg.graph)
    show = set(args.show)
    for r in records:
        print_record(r, show=show)
    report_trace(records, args.trace)
    print(f"cosim: {ran} ticks, {len(names)} processes", flush=True)
    shutil.rmtree(trace_dir)
    return 0


def _stop(children: Mapping[str, "subprocess.Popen[bytes]"], timeout_s: float) -> None:
    """Wait up to `timeout_s` for each child to exit; terminate, and then kill, the ones that do not."""
    for p in children.values():
        try:
            p.wait(timeout_s)
        except subprocess.TimeoutExpired:
            p.terminate()
    for p in children.values():
        try:
            p.wait(5.0)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()


def new_run_id(mode: str) -> str:
    return f"larry-{mode}-{os.getpid()}-{secrets.token_hex(3)}"


def record_args(args: argparse.Namespace, mode: str, run_id: str | None = None) -> list[str]:
    """The recording arguments of a child process: the same directory, this run's id."""
    if args.record is None:
        return []
    if any(args.record.glob("*.mcap")):
        raise SystemExit(f"{args.record}: already holds a recording; record each run into its own directory")
    return ["--record", str(args.record), "--run-id", run_id or new_run_id(mode)]


@contextlib.contextmanager
def recording(args: argparse.Namespace, cfg: Resolved, names: list[str], mode: str, unit: str | None = None) -> Iterator[OnTick | None]:
    """With --record DIR: an on_tick hook that records `names` to DIR/<unit>.mcap (larry.recording).
    A free-running recorder drops records when its writer falls behind; a lockstep one waits."""
    if args.record is None:
        yield None
        return
    from larry.recording import Recorder

    unit = unit or ",".join(names)
    lockstep = mode in ("lockstep", "cosim")
    path = args.record / f"{unit}.mcap"
    try:
        recorder = Recorder(
            path, cfg, names, run_id=args.run_id or new_run_id(mode),
            unit=unit, mode=mode, clock="manual" if lockstep else "monotonic", drop=not lockstep,
        )  # fmt: skip
    except FileExistsError as e:
        raise SystemExit(f"{path}: exists; record each run into its own directory") from e
    try:
        yield recorder
    finally:
        recorder.close()
        dropped = f", {recorder.dropped} dropped" if recorder.dropped else ""
        print(f"recorded {recorder.path}: {recorder.written} records{dropped}", flush=True)


def hooks(*fs: OnTick | None) -> OnTick | None:
    """Several on_tick hooks as one, in order."""
    chosen = [f for f in fs if f is not None]
    if len(chosen) <= 1:
        return chosen[0] if chosen else None

    def every(r: TickRecord) -> None:
        for f in chosen:
            f(r)

    return every


def report_trace(records: list[TickRecord], path: Path | None) -> None:
    """Print the trace digest (equal digests: equal traces); write the trace if asked."""
    from larry import trace

    if path is not None:
        path.write_text("".join(trace.encode(r) + "\n" for r in records))
    print(f"trace {trace.digest(records)} ({len(records)} records)", flush=True)


def load_config(args: argparse.Namespace) -> Resolved:
    try:
        if args.resolved is not None:
            return load_artifact(args.resolved)
        return load(args.config, *args.overlay)
    except ConfigError as e:
        raise SystemExit(f"invalid config: {e}") from e


def override(sets: list[str]) -> dict[str, Any]:
    """`--set a.b.c=VALUE` (VALUE in TOML syntax) -> {"a": {"b": {"c": VALUE}}}, merged."""
    out: dict[str, Any] = {}
    for item in sets:
        key, sep, value = item.partition("=")
        if not sep or not key:
            raise SystemExit(f"--set {item!r}: expected KEY=VALUE")
        try:
            parsed = tomllib.loads(f"v = {value}")["v"]
        except tomllib.TOMLDecodeError as e:
            raise SystemExit(f"--set {item!r}: VALUE is not a TOML value: {e}") from e
        *path, last = key.split(".")
        table = out
        for part in path:
            table = table.setdefault(part, {})
        table[last] = parsed
    return out


def replay(args: argparse.Namespace) -> int:
    """Replay a recording (larry.replay). Without -O/--set: a bit-for-bit check (exit 1 on a
    divergence). With them: a what-if, which reports where the outputs first change."""
    from larry import recording
    from larry.config import apply
    from larry.replay import Divergence, replay_nodes, replay_subgraph

    try:
        rec = recording.read(args.paths)
        what_if = bool(args.overlay or args.set)
        cfg = apply(rec.cfg.data, tuple(args.overlay), override(args.set), rec.cfg.sources) if what_if else rec.cfg
        print(recording.info(rec), flush=True)
        if args.live:
            live = [n for group in args.live for n in group.split(",")]
            _, divergences = replay_subgraph(rec, live, cfg, what_if=what_if)
            title = f"subgraph {','.join(live)} live, the rest recorded"
        else:
            divergences = replay_nodes(rec, cfg, what_if=what_if)
            title = "node by node, each from its own recorded inputs"
    except (recording.RecordingError, ConfigError) as e:
        raise SystemExit(f"replay: {e}") from e
    print(f"replay {title}; config {cfg.hash}" + (f" (what-if; recorded {rec.cfg.hash})" if what_if else ""), flush=True)

    def line(name: str, d: Divergence | None) -> str:
        if d is None:
            return f"  {name:20s} bit-for-bit equal"
        t = (d.t - rec.records[name][0].t) / NS_PER_S  # from the node's first tick
        return (f"  {name:20s} differs first at k={d.k} t={t:.2f}s {d.port}: "
                f"recorded [{', '.join(map(_show, d.recorded))}] replayed [{', '.join(map(_show, d.replayed))}]")  # fmt: skip

    for name, d in divergences.items():
        print(line(name, d), flush=True)
    return 1 if any(divergences.values()) and not what_if else 0


def main() -> None:
    common = argparse.ArgumentParser(add_help=False)
    source = common.add_mutually_exclusive_group()
    source.add_argument("--config", type=Path, default=DEFAULT_CONFIG, help="base TOML (default: %(default)s)")
    source.add_argument("--resolved", type=Path, help="resolved artifact from `larry.config check -o`")
    common.add_argument("-O", "--overlay", type=Path, action="append", default=[], help="overlay TOML (repeatable)")
    common.add_argument("--transport", choices=["iceoryx2", "zmq", "memory"], help="override [run].transport")
    common.add_argument("--record", type=Path, metavar="DIR", help="record every tick to DIR/<process>.mcap (docs/recording.md)")
    common.add_argument("--run-id", help=argparse.SUPPRESS)  # set by launch/cosim: one run id for all files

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
    p_lock.add_argument("--trace", type=Path, help="write the trace (JSON lines) here")
    p_cosim = sub.add_parser("cosim", parents=[common], help="lockstep across processes: the external runner")
    p_cosim.add_argument("--ticks", type=int, default=100)
    p_cosim.add_argument("--show", action="append", default=[], metavar="NODE[.PORT]", help="print only these nodes or ports (repeatable)")
    p_cosim.add_argument("--group", action="append", default=[], metavar="A,B,C", help="run these nodes in one process")
    p_cosim.add_argument("--external", action="append", default=[], metavar="A,B,C", help="a process to start by hand (the runner prints its command)")
    p_cosim.add_argument("--bind", default="tcp://127.0.0.1:*", help="the runner's control endpoint (default: %(default)s)")
    p_cosim.add_argument("--trace", type=Path, help="write the merged trace (JSON lines) here")
    p_member = sub.add_parser("member", parents=[common], help="one process of a cosim run (started by the runner)")
    p_member.add_argument("names", nargs="+")
    p_member.add_argument("--runner", required=True, metavar="ENDPOINT", help="the runner's control endpoint")
    p_member.add_argument("--namespace", required=True, help="prefix of this run's iceoryx2 services")
    p_member.add_argument("--trace", type=Path, required=True, help="write this process's trace here")
    for p in (p_cosim, p_member):
        p.add_argument("--timeout", type=float, default=10.0, help="seconds a tick may take (default: %(default)s)")
        p.add_argument("--start-timeout", type=float, default=60.0, help="seconds to start every process (default: %(default)s)")
    p_replay = sub.add_parser("replay", help="replay a recording, checked bit for bit; with -O/--set, a what-if")
    p_replay.add_argument("paths", type=Path, nargs="+", metavar="PATH", help="MCAP files, or a directory of them (one run)")
    p_replay.add_argument("--live", action="append", default=[], metavar="A,B,C", help="run these nodes together; the others replay their recording")
    p_replay.add_argument("-O", "--overlay", type=Path, action="append", default=[], help="what-if: an overlay over the recorded config")
    p_replay.add_argument("--set", action="append", default=[], metavar="KEY=VALUE", help="what-if: e.g. nodes.emergency_brake.params.threshold_m=4.0")
    args = parser.parse_args()

    if args.mode == "replay":
        raise SystemExit(replay(args))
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
        make = with_links(cfg, process_transports(transport_kind), udp_link)
        show = None if args.quiet else (lambda r: print_record(r, t0, set(args.show)))
        with recording(args, cfg, [i.name for i in instances], args.mode) as record:
            on_tick = hooks(show, record)
            if args.mode == "group":
                pairs = [(i, make(i.name)) for i in instances]
                run_lockstep(pairs, clock, cfg.run.period_ns, None, on_tick=on_tick, shutdown=shutdown)
                print(f"exit {','.join(args.names)}", flush=True)
            else:
                [instance] = instances
                schedule = run_node(instance, make(instance.name), clock, cfg.run.period_ns, shutdown, on_tick=on_tick)
                print(f"exit {instance.name}: {schedule.late} late, {schedule.missed} missed", flush=True)
    elif args.mode in ("cosim", "member"):
        if transport_kind != "iceoryx2":
            raise SystemExit(f"{args.mode} runs on iceoryx2 inside the mission unit and UDP on the links, not {transport_kind!r}")
        raise SystemExit(cosim(args, cfg) if args.mode == "cosim" else member(args, cfg))
    elif args.mode == "launch":
        if transport_kind == "memory":
            raise SystemExit("transport 'memory' only works in lockstep mode (one process)")
        raise SystemExit(launch(args, cfg, transport_kind))
    else:
        make = with_links(cfg, lockstep_transports(transport_kind), None)
        instances = [(i, make(i.name)) for i in cfg.graph.instances]
        show = set(args.show)
        records: list[TickRecord] = []

        def keep(r: TickRecord) -> None:
            records.append(r)
            print_record(r, show=show)

        with recording(args, cfg, [i.name for i, _ in instances], "lockstep", "lockstep") as record:
            run_lockstep(instances, ManualClock(), cfg.run.period_ns, args.ticks, on_tick=hooks(keep, record))
        report_trace(records, args.trace)


if __name__ == "__main__":
    main()
