"""Fake operator console: type commands, see acks and telemetry (MAVLink over UDP).

    uv run python -m fakes.operator_cli -O configs/sim_mavlink.toml
    > start_up
    > task 30 0

Commands: start_up, leave_base, task X Y, abort, return_to_base, unload_done,
clear_fault. `--send CMD` (repeatable) sends commands at start, for scripts.

It uses the link addresses and the seeded loss of the config's `operator`
node (start the system with `larry.run launch ... --exclude operator`). The
logic is fakes.operator.step, the same as the scripted `fake.operator` node;
this module is only the adapter: stdin, stdout, sockets, and the wall clock.
"""

import argparse
import select
import sys
from pathlib import Path

from larry.clock import MonotonicClock, Periodic, Shutdown
from larry.config import ConfigError, load
from larry.messages import MavlinkFrame
from larry.ports import StreamIn, StreamOut
from larry.run import DEFAULT_CONFIG
from larry.transports.link import Loss, Lossy
from larry.transports.udp import UdpLink

from fakes.nodes.operator import FakeOperator
from fakes.operator import Order, OperatorState, parse_order, step


def read_stdin() -> list[str]:
    lines: list[str] = []
    while select.select([sys.stdin], [], [], 0.0)[0]:
        line = sys.stdin.readline()
        if not line:  # EOF
            break
        lines.append(line.strip())
    return [line for line in lines if line]


def main() -> None:
    parser = argparse.ArgumentParser(description="Fake operator console (MAVLink over UDP).")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("-O", "--overlay", type=Path, action="append", default=[])
    parser.add_argument("--node", default="operator", help="the config's operator node (for links and params)")
    parser.add_argument("--send", action="append", default=[], help="command to send at start (repeatable)")
    parser.add_argument("--seconds", type=float, help="exit after this long")
    args = parser.parse_args()

    try:
        cfg = load(args.config, *args.overlay)
        inst = cfg.graph.instance(args.node)
    except (ConfigError, KeyError) as e:
        raise SystemExit(f"invalid config: {e}") from e
    if not isinstance(inst.node, FakeOperator):
        raise SystemExit(f"{args.node} is a {type(inst.node).__name__}, not a fake operator")
    up, down = inst.wiring["uplink"], inst.wiring["downlink"]
    links = {name: cfg.links[name] for name in (up, down)}
    udp = UdpLink({name: (link.host, link.port) for name, link in links.items()})
    transport = Lossy(udp, {name: Loss(link.loss, link.seed) for name, link in links.items()})
    reader = transport.stream_reader(StreamIn(MavlinkFrame, depth=64, service=down))
    writer = transport.stream_writer(StreamOut(MavlinkFrame, service=up))

    shutdown = Shutdown().install()
    clock = MonotonicClock(shutdown)
    schedule = Periodic(clock, cfg.run.period_ns)
    t = schedule.deadline
    end = None if args.seconds is None else t + round(args.seconds * 1e9)
    state = OperatorState()
    pending: list[str] = list(args.send)
    print(f"operator: up={up} {links[up].host}:{links[up].port}, down={down}; loss up={links[up].loss}", flush=True)
    while not shutdown.requested and (end is None or t < end):
        orders: list[Order] = []
        for text in pending + read_stdin():
            try:
                orders.append(parse_order(text))
            except ValueError as e:
                print(f"error: {e}", flush=True)
        pending = []
        state, frames, events = step(state, reader.take(), orders, t, retry_s=inst.node.retry_s, heartbeat_s=inst.node.heartbeat_s)
        for f in frames:
            writer.write(f)
        for e in events:
            print(e, flush=True)
        t = schedule.wait_next()


if __name__ == "__main__":
    main()
