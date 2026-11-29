"""Recording: what every node read and wrote at every tick, in MCAP (docs/recording.md).

The recorder is an `on_tick` hook (larry.runtime.OnTick). It sees the same
TickRecord in every mode (node, group, lockstep, cosim member), so it is
independent of the transport and of the nodes. One file per process.

File layout (MCAP, chunked, zstd):
- metadata `larry.recording`: format, run id, unit (the process's nodes), mode, clock, byte order;
- metadata `larry.artifact`: the resolved config artifact (larry.config): config, its hash, schema hashes;
- one channel per node port, topic `/<node>/in/<port>` or `/<node>/out/<port>`;
- one message per channel per tick: log time = publish time = t (the tick time), sequence = k;
- schema per message type: name `larry::Distance`, encoding `larry-idl`, data the type's
  canonical IDL definition (larry.messages.SCHEMAS; its hash is SCHEMA_HASH);
- message encoding `larry-c`: the tick's items of the port, concatenated, each in the
  C layout of its type (bytes(msg)); an event id is a uint32 (an IDL enum is 32 bits);
- metadata `larry.stats` at close: records written, records dropped.

The tick thread only puts the TickRecord on a bounded queue. A writer thread
encodes and writes. Messages are owned copies (larry.ports), so encoding later is
safe. When the queue is full, a free-running recorder drops the record and counts
it (recording must not stall control); a lockstep recorder waits (time is simulated).

`read` checks a recording before anyone uses it: one run, the config artifact
against this code (larry.config.from_artifact), every channel's schema against
larry.messages.SCHEMAS. Drift is an error, never a silent misread.

  uv run python -m larry.recording info build/rec      # a directory (one run) or files
"""

import argparse
import ctypes
import json
import queue
import struct
import sys
import threading
from array import array
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass, fields
from enum import IntEnum
from pathlib import Path
from typing import Any, BinaryIO, final

from mcap.exceptions import McapError
from mcap.records import Channel, Message as McapMessage, Metadata, Schema
from mcap.stream_reader import StreamReader
from mcap.writer import CompressionType, Writer

from larry import messages
from larry.clock import Time
from larry.config import ConfigError, Resolved, from_artifact
from larry.graph import Instance
from larry.message import Message
from larry.ports import EventIn, EventOut, Port
from larry.runtime import TickRecord

FORMAT = "1"
PROFILE = "larry"
SCHEMA_ENCODING = "larry-idl"
MESSAGE_ENCODING = "larry-c"
EVENT_ID = "I"  # array typecode of an event id: uint32 (IDL enums are 32 bits)
QUEUE_SIZE = 4096  # records: 40 s of the largest config (10 nodes at 10 Hz)
CHUNK_SIZE = 64 * 1024  # uncompressed bytes; a killed process loses at most the open chunk (about 5 s)


class RecordingError(ValueError):
    pass


def topic(node: str, direction: str, port: str) -> str:
    return f"/{node}/{direction}/{port}"


def _is_event(port: Port) -> bool:
    return isinstance(port, (EventIn, EventOut))


def _ports(instance: Instance) -> list[tuple[str, str, Port]]:
    """(direction, port name, port) of an instance, inputs first, in declaration order."""
    ins: list[tuple[str, str, Port]] = [("in", n, p) for n, p in instance.inputs.items()]
    return ins + [("out", n, p) for n, p in instance.outputs.items()]


def encode(items: tuple[Any, ...], event: bool) -> bytes:
    if event:
        return array(EVENT_ID, items).tobytes()
    return b"".join(bytes(m) for m in items)


def decode(data: bytes, port: Port) -> tuple[Any, ...]:
    if _is_event(port):
        enum: type[IntEnum] = port.type
        return tuple(enum(i) for i in array(EVENT_ID, data))
    cls: type[Message] = port.type
    size = ctypes.sizeof(cls)
    if len(data) % size:
        raise RecordingError(f"{cls.type_name()}: {len(data)} bytes is not a multiple of {size}")
    return tuple(cls.from_buffer_copy(data, i) for i in range(0, len(data), size))


# --- writing ------------------------------------------------------------------------------------


@final
class Recorder:
    """An OnTick hook that writes every TickRecord of `nodes` to an MCAP file."""

    __slots__ = ("_path", "_file", "_writer", "_channels", "_queue", "_thread", "_drop", "_written", "_dropped", "_error")

    def __init__(
        self,
        path: Path,
        cfg: Resolved,
        nodes: Iterable[str],
        *,
        run_id: str,
        unit: str,
        mode: str,
        clock: str,
        drop: bool,
        queue_size: int = QUEUE_SIZE,
    ) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        self._path = path
        self._file: BinaryIO = open(path, "xb")  # never overwrite a recording
        self._writer = Writer(self._file, chunk_size=CHUNK_SIZE, compression=CompressionType.ZSTD)
        self._writer.start(profile=PROFILE, library="larry.recording")
        names = list(nodes)
        self._writer.add_metadata("larry.recording", {
            "format": FORMAT, "run_id": run_id, "unit": unit, "mode": mode, "clock": clock,
            "byte_order": sys.byteorder, "nodes": ",".join(names), "config_hash": cfg.hash,
        })  # fmt: skip
        # Keys in config order, not sorted: the replayed graph keeps the recorded node order (OQ-28).
        self._writer.add_metadata("larry.artifact", {"json": json.dumps(cfg.artifact())})
        schemas: dict[str, int] = {}
        self._channels: dict[str, list[tuple[int, str, str, bool]]] = {}  # node -> (channel, direction, port, event)
        for name in names:
            instance = cfg.graph.instance(name)
            channels: list[tuple[int, str, str, bool]] = []
            for direction, port_name, port in _ports(instance):
                type_name = _type_name(port)
                if type_name not in schemas:
                    schemas[type_name] = self._writer.register_schema(type_name, SCHEMA_ENCODING, messages.SCHEMAS[type_name].encode())
                meta = {"node": name, "direction": direction, "port": port_name, "service": port.service,
                        "kind": "event" if _is_event(port) else "stream"}  # fmt: skip
                cid = self._writer.register_channel(topic(name, direction, port_name), MESSAGE_ENCODING, schemas[type_name], meta)
                channels.append((cid, direction, port_name, _is_event(port)))
            self._channels[name] = channels
        self._queue: queue.Queue[TickRecord | None] = queue.Queue(queue_size)
        self._drop = drop
        self._written = 0
        self._dropped: dict[str, int] = {}
        self._error: BaseException | None = None
        self._thread = threading.Thread(target=self._run, name="larry.recording", daemon=True)
        self._thread.start()

    def __call__(self, r: TickRecord) -> None:
        if r.node not in self._channels:
            return
        if not self._drop:
            self._queue.put(r)
            return
        try:
            self._queue.put_nowait(r)
        except queue.Full:
            self._dropped[r.node] = self._dropped.get(r.node, 0) + 1

    def _run(self) -> None:
        try:
            while (r := self._queue.get()) is not None:
                ports = {"in": r.inputs, "out": r.outputs}
                for cid, direction, port, event in self._channels[r.node]:
                    data = encode(getattr(ports[direction], port), event)
                    self._writer.add_message(cid, log_time=r.t, data=data, publish_time=r.t, sequence=r.k)
                self._written += 1
        except BaseException as e:  # reported by close(); the tick thread never blocks on it
            self._error = e
            while self._queue.get() is not None:  # keep draining so put() never blocks
                pass

    def close(self) -> None:
        self._queue.put(None)
        self._thread.join()
        try:
            stats = {"records": str(self._written), "dropped": json.dumps(self._dropped, sort_keys=True)}
            self._writer.add_metadata("larry.stats", stats)
            self._writer.finish()
        finally:
            self._file.close()
        if self._error is not None:
            raise RecordingError(f"recording failed: {self._error!r}") from self._error

    @property
    def path(self) -> Path:
        return self._path

    @property
    def written(self) -> int:
        """Records written (complete after `close`)."""
        return self._written

    @property
    def dropped(self) -> int:
        return sum(self._dropped.values())

    def __enter__(self) -> "Recorder":
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()


def _type_name(port: Port) -> str:
    if _is_event(port):
        return next(n for n, e in messages.EVENT_REGISTRY.items() if e is port.type)
    return port.type.type_name()


# --- reading ------------------------------------------------------------------------------------


@final
@dataclass(frozen=True)
class Unit:
    """One file: one process's nodes."""

    path: Path
    unit: str
    mode: str
    clock: str
    nodes: tuple[str, ...]
    records: int  # as reported at close; -1: the file has no footer (the process was killed)
    dropped: Mapping[str, int]


@final
@dataclass(frozen=True)
class Recording:
    """A checked recording: the recorded config, and per node its tick records, in k order.

    Each node's records are complete and contiguous from k = 0 (a node's replay
    needs every tick from init). Ticks after a gap (dropped records, or the
    unfinished tail of a killed process) are cut off and counted in `cut`.
    """

    run_id: str
    cfg: Resolved
    units: tuple[Unit, ...]
    records: Mapping[str, tuple[TickRecord, ...]]
    cut: Mapping[str, int]

    @property
    def nodes(self) -> tuple[str, ...]:
        return tuple(i.name for i in self.cfg.graph.instances if i.name in self.records)

    def unit_of(self, node: str) -> Unit:
        """The file (process) that recorded `node`."""
        return next(u for u in self.units if node in u.nodes)


def files(paths: Iterable[Path]) -> list[Path]:
    """Recording files: each path is a file, or a directory of `*.mcap` files (one run)."""
    out: list[Path] = []
    for p in paths:
        found = sorted(p.glob("*.mcap")) if p.is_dir() else [p]
        if not found:
            raise RecordingError(f"{p}: no *.mcap files")
        out += found
    return out


@final
@dataclass
class _File:
    meta: dict[str, dict[str, str]]
    schemas: dict[int, Schema]
    channels: dict[int, Channel]
    messages: list[McapMessage]
    finished: bool


def _scan(path: Path) -> _File:
    out = _File({}, {}, {}, [], finished=False)
    with open(path, "rb") as f:
        try:
            for rec in StreamReader(f, validate_crcs=True).records:
                match rec:
                    case Metadata():
                        out.meta[rec.name] = rec.metadata
                    case Schema():
                        out.schemas[rec.id] = rec
                    case Channel():
                        out.channels[rec.id] = rec
                    case McapMessage():
                        out.messages.append(rec)
                    case _:
                        pass
            out.finished = True
        except (McapError, EOFError, ValueError, struct.error):
            pass  # a killed process leaves no footer, and maybe half a chunk: keep what was read
    return out


def _check_schema(where: str, schema: Schema, port: Port) -> None:
    name = _type_name(port)
    code = messages.SCHEMAS[name]
    recorded = schema.data.decode()
    if schema.encoding != SCHEMA_ENCODING or schema.name != name or recorded != code:
        raise RecordingError(
            f"{where}: schema drift: the recording has {schema.name} = {recorded!r}, this code has {name} = {code!r}"
        )


def read(paths: Iterable[Path]) -> Recording:
    """Read and check the files of one run (see the module docstring)."""
    scanned = [(p, _scan(p)) for p in files(paths)]
    metas = [(p, f.meta.get("larry.recording"), f.meta.get("larry.artifact")) for p, f in scanned]
    for p, rec_meta, art in metas:
        if rec_meta is None or art is None or rec_meta.get("format") != FORMAT:
            raise RecordingError(f"{p}: not a larry recording of format {FORMAT}")
        if rec_meta["byte_order"] != sys.byteorder:
            raise RecordingError(f"{p}: recorded on a {rec_meta['byte_order']}-endian host")
    if len({m["run_id"] for _, m, _ in metas if m is not None}) != 1:
        raise RecordingError(f"files of more than one run: {sorted({m['run_id'] for _, m, _ in metas if m is not None})}")
    if len({a["json"] for _, _, a in metas if a is not None}) != 1:
        raise RecordingError("the files of one run hold different configs")
    first, rec_meta, art = metas[0]
    assert rec_meta is not None and art is not None
    try:
        cfg = from_artifact(json.loads(art["json"]), f"{first}: larry.artifact")
    except ConfigError as e:
        raise RecordingError(f"config or schema drift: {e}") from e

    units: list[Unit] = []
    records: dict[str, tuple[TickRecord, ...]] = {}
    cut: dict[str, int] = {}
    for path, f in scanned:
        meta = f.meta["larry.recording"]
        nodes = tuple(meta["nodes"].split(","))
        stats = f.meta.get("larry.stats")
        units.append(Unit(path, meta["unit"], meta["mode"], meta["clock"], nodes,
                          int(stats["records"]) if stats and f.finished else -1, json.loads(stats["dropped"]) if stats else {}))  # fmt: skip
        for node in nodes:
            if node in records:
                raise RecordingError(f"node {node!r} is in more than one file")
        records.update(_records(path, f, cfg, nodes, cut))
    return Recording(rec_meta["run_id"], cfg, tuple(units), records, cut)


def _records(path: Path, f: _File, cfg: Resolved, nodes: Sequence[str], cut: dict[str, int]) -> dict[str, tuple[TickRecord, ...]]:
    ports: dict[int, tuple[str, str, str, Port]] = {}  # channel -> (node, direction, port name, port)
    for cid, ch in f.channels.items():
        node, direction, port_name = ch.metadata["node"], ch.metadata["direction"], ch.metadata["port"]
        try:
            instance = cfg.graph.instance(node)
            port = (instance.inputs if direction == "in" else instance.outputs)[port_name]
        except KeyError as e:
            raise RecordingError(f"{path}: channel {ch.topic}: no such port in the recorded config") from e
        if ch.message_encoding != MESSAGE_ENCODING:
            raise RecordingError(f"{path}: channel {ch.topic}: message encoding {ch.message_encoding!r}")
        _check_schema(f"{path}: {ch.topic}", f.schemas[ch.schema_id], port)
        ports[cid] = (node, direction, port_name, port)
    expected = {n: {(d, p) for (nn, d, p, _) in ports.values() if nn == n} for n in nodes}
    for n in nodes:
        instance = cfg.graph.instance(n)
        if expected[n] != {(d, p) for d, p, _ in _ports(instance)}:
            raise RecordingError(f"{path}: node {n!r}: the channels do not match its ports")

    ticks: dict[str, dict[int, tuple[Time, dict[tuple[str, str], tuple[Any, ...]]]]] = {n: {} for n in nodes}
    for m in f.messages:
        node, direction, port_name, port = ports[m.channel_id]
        t, values = ticks[node].setdefault(m.sequence, (m.log_time, {}))
        if t != m.log_time:
            raise RecordingError(f"{path}: {node} tick {m.sequence}: two tick times")
        values[(direction, port_name)] = decode(m.data, port)

    out: dict[str, tuple[TickRecord, ...]] = {}
    for n in nodes:
        node = cfg.graph.instance(n).node
        complete: list[TickRecord] = []
        for k in range(len(ticks[n])):
            if k not in ticks[n] or len(ticks[n][k][1]) != len(expected[n]):
                break  # a gap: everything after it is unusable for replay
            t, values = ticks[n][k]
            inputs = node.inputs(**{p: v for (d, p), v in values.items() if d == "in"})
            outputs = node.outputs(**{p: v for (d, p), v in values.items() if d == "out"})
            complete.append(TickRecord(k, t, n, inputs, outputs))
        out[n] = tuple(complete)
        if len(ticks[n]) > len(complete):
            cut[n] = len(ticks[n]) - len(complete)
    return out


def items(r: TickRecord) -> list[tuple[str, tuple[Any, ...]]]:
    """("in.port" | "out.port", values) of a record, inputs first."""
    return [(f"{d}.{f.name}", getattr(ports, f.name)) for d, ports in (("in", r.inputs), ("out", r.outputs)) for f in fields(ports)]


# --- command line -------------------------------------------------------------------------------


def info(rec: Recording) -> str:
    lines = [f"run {rec.run_id}, config {rec.cfg.hash} from {', '.join(rec.cfg.sources) or '(artifact)'}"]
    for u in rec.units:
        closed = f"{u.records} records" if u.records >= 0 else "not closed (process killed?)"
        dropped = f", dropped {dict(u.dropped)}" if u.dropped else ""
        lines.append(f"  {u.path.name}: {u.mode}, {u.clock} clock, {closed}{dropped}")
        for n in u.nodes:
            rs = rec.records[n]
            span = f"t {(rs[-1].t - rs[0].t) / 1e9:.2f} s" if rs else "empty"
            cut = f", {rec.cut[n]} ticks cut after a gap" if n in rec.cut else ""
            lines.append(f"    {n:20s} {len(rs):5d} ticks, {span}{cut}")
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="Inspect a Larry recording.")
    sub = parser.add_subparsers(dest="cmd", required=True)
    p_info = sub.add_parser("info", help="check a recording and summarize it")
    p_info.add_argument("paths", type=Path, nargs="+", help="MCAP files, or a directory of them (one run)")
    args = parser.parse_args()
    try:
        print(info(read(args.paths)))
    except RecordingError as e:
        sys.exit(f"invalid recording: {e}")


if __name__ == "__main__":
    main()
