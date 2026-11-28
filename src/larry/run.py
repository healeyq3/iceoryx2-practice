"""Run Larry's nodes. The same node code runs in every mode; only the runner,
clock, and transport change.

  # one process per node, real time (two terminals); --transport iceoryx2 | zmq
  uv run python -m larry.run node emergency_brake
  uv run python -m larry.run node ultrasonic_sensor

  # all nodes in one process, lockstep, simulated time (instant):
  uv run python -m larry.run lockstep --transport memory   # or iceoryx2, zmq
"""

import argparse
from collections.abc import Callable
from typing import Any

from larry.clock import NS_PER_S, ManualClock, MonotonicClock, Shutdown
from larry.nodes.emergency_brake import EmergencyBrake
from larry.nodes.ultrasonic_sensor import UltrasonicSensor
from larry.ports import Transport
from larry.runtime import Node, TickRecord, run_lockstep, run_node

PERIOD = NS_PER_S // 10  # 10 Hz (R-N-01)

NODES: dict[str, Node[Any, Any, Any]] = {
    n.name: n for n in (UltrasonicSensor(), EmergencyBrake())
}


def print_record(r: TickRecord, t0: int = 0) -> None:
    produced = {k: v for k, v in vars(r.outputs).items() if v}
    if produced:
        shown = ", ".join(f"{k}={list(v)}" for k, v in produced.items())
        print(f"k={r.k:3d}  t={(r.t - t0) / NS_PER_S:6.2f}s  {r.node:18s} {shown}")


def lockstep_transports(kind: str) -> Callable[[str], Transport]:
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


def process_transport(kind: str, node_name: str) -> Transport:
    """One node per process: real IPC."""
    if kind == "zmq":
        from larry.transports.zeromq import DEFAULT_DIR, Network

        return Network(DEFAULT_DIR).transport(node_name)
    from larry.transports.iox import IoxTransport

    return IoxTransport(node_name)


def main() -> None:
    parser = argparse.ArgumentParser(description="Run Larry's nodes.")
    sub = parser.add_subparsers(dest="mode", required=True)
    p_node = sub.add_parser("node", help="one node, real time, iceoryx2 IPC")
    p_node.add_argument("name", choices=sorted(NODES))
    p_node.add_argument("--transport", choices=["iceoryx2", "zmq"], default="iceoryx2")
    p_lock = sub.add_parser("lockstep", help="all nodes, one process, simulated time")
    p_lock.add_argument("--transport", choices=["memory", "iceoryx2", "zmq"], default="memory")
    p_lock.add_argument("--ticks", type=int, default=100)
    args = parser.parse_args()

    if args.mode == "node":
        node = NODES[args.name]
        shutdown = Shutdown().install()
        clock = MonotonicClock(shutdown)
        t0 = clock.now()
        schedule = run_node(
            node, process_transport(args.transport, node.name), clock, PERIOD, shutdown, on_tick=lambda r: print_record(r, t0)
        )
        print(f"exit: {schedule.late} late, {schedule.missed} missed")
    else:
        make = lockstep_transports(args.transport)
        nodes = [(n, make(n.name)) for n in NODES.values()]
        run_lockstep(nodes, ManualClock(), PERIOD, args.ticks, on_tick=print_record)


if __name__ == "__main__":
    main()
