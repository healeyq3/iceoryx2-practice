"""Run Larry's nodes. The same node code runs in every mode; only the runner,
clock, and transport change.

  # one process per node, real time, iceoryx2 shared memory (two terminals):
  uv run python -m larry.run node ultrasonic_sensor
  uv run python -m larry.run node emergency_brake

  # all nodes in one process, lockstep, simulated time (instant):
  uv run python -m larry.run lockstep --transport memory
  uv run python -m larry.run lockstep --transport iceoryx2
"""

import argparse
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


def make_transport(kind: str, node_name: str, bus: Any) -> Transport:
    if kind == "memory":
        return bus.transport(node_name)
    import iceoryx2 as iox2

    from larry.transports.iox import IoxTransport

    return IoxTransport(node_name, iox2.ServiceType.Local)


def main() -> None:
    parser = argparse.ArgumentParser(description="Run Larry's nodes.")
    sub = parser.add_subparsers(dest="mode", required=True)
    p_node = sub.add_parser("node", help="one node, real time, iceoryx2 IPC")
    p_node.add_argument("name", choices=sorted(NODES))
    p_lock = sub.add_parser("lockstep", help="all nodes, one process, simulated time")
    p_lock.add_argument("--transport", choices=["memory", "iceoryx2"], default="memory")
    p_lock.add_argument("--ticks", type=int, default=100)
    args = parser.parse_args()

    if args.mode == "node":
        from larry.transports.iox import IoxTransport

        node = NODES[args.name]
        shutdown = Shutdown().install()
        clock = MonotonicClock(shutdown)
        t0 = clock.now()
        schedule = run_node(
            node, IoxTransport(node.name), clock, PERIOD, shutdown, on_tick=lambda r: print_record(r, t0)
        )
        print(f"exit: {schedule.late} late, {schedule.missed} missed")
    else:
        from larry.transports.memory import Bus

        bus = Bus()
        nodes = [(n, make_transport(args.transport, n.name, bus)) for n in NODES.values()]
        run_lockstep(nodes, ManualClock(), PERIOD, args.ticks, on_tick=print_record)


if __name__ == "__main__":
    main()
