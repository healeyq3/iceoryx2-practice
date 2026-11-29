"""Tick records as text: one JSON line per record, exact to the bit.

A lockstep run is deterministic (docs/lockstep.md §3), so its trace is a
fingerprint: two runs of one config agree if and only if their traces are
equal. This module makes traces comparable across processes:

- `encode` / `decode`: a TickRecord <-> one line. A message is its bytes in hex
  (padding included, as `Message.__eq__` compares), an event is its int.
  `decode` needs the graph, for the port types.
- `merge`: the traces of several processes -> the order of a single-process
  run: by tick, then by the graph's instance order.
- `digest`: a short hash of a whole trace.

In a lockstep run across processes, every process writes its own trace file.
The runner (larry.cosim.Runner) never reads one; the `cosim` command merges
them after the run, to print them and their digest.
"""

import hashlib
import json
from collections.abc import Iterable, Mapping
from dataclasses import fields
from pathlib import Path
from typing import Any

from larry.graph import Graph
from larry.message import Message
from larry.ports import EventIn, EventOut, Port, input_ports, output_ports
from larry.runtime import TickRecord


def _values(ports: Any) -> dict[str, list[str | int]]:
    return {f.name: [_value(v) for v in getattr(ports, f.name)] for f in fields(ports)}


def _value(v: Message | int) -> str | int:
    return int(v) if isinstance(v, int) else bytes(v).hex()  # an event id (IntEnum), or a message's bytes


def encode(r: TickRecord) -> str:
    return json.dumps(
        {"k": r.k, "t": r.t, "node": r.node, "inputs": _values(r.inputs), "outputs": _values(r.outputs)},
        separators=(",", ":"),
    )


def _port_values(cls: type, ports: Mapping[str, Port], values: Mapping[str, list[Any]]) -> Any:
    def one(port: Port, v: Any) -> Any:
        if isinstance(port, (EventIn, EventOut)):
            return port.type(v)
        return port.type.from_buffer_copy(bytes.fromhex(v))

    return cls(**{name: tuple(one(ports[name], v) for v in vs) for name, vs in values.items()})


def decode(line: str, graph: Graph) -> TickRecord:
    d = json.loads(line)
    node = graph.instance(d["node"]).node
    inputs = _port_values(node.inputs, input_ports(node.inputs), d["inputs"])
    outputs = _port_values(node.outputs, output_ports(node.outputs), d["outputs"])
    return TickRecord(d["k"], d["t"], d["node"], inputs, outputs)


def merge(traces: Iterable[Iterable[TickRecord]], graph: Graph) -> list[TickRecord]:
    order = {inst.name: i for i, inst in enumerate(graph.instances)}
    return sorted((r for trace in traces for r in trace), key=lambda r: (r.k, order[r.node]))


def digest(records: Iterable[TickRecord]) -> str:
    h = hashlib.sha256()
    for r in records:
        h.update(encode(r).encode())
        h.update(b"\n")
    return h.hexdigest()[:16]


def read(path: Path, graph: Graph) -> list[TickRecord]:
    return [decode(line, graph) for line in path.read_text().splitlines() if line]
