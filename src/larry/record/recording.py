"""Recording (R-N-05): every step of one node, as it ran, in a JSON-lines file.

    line 1:  {"node": NAME, "config": {...resolved config...}, "config_hash": H, "schema_hashes": {...}}
    line k:  {"act": {"t_ns": .., "causes": [..]}, "inputs": {port: ..}, "outputs": {port: ..}}

One node per process, so each process records its own node: no recorder
process, no gathering of data across processes. A step record has exactly
what the step function saw (inputs, activation) and produced (outputs), so
replay (larry.record.replay) is the step function applied to the record.

Values are encoded by the port spec (larry.core.ports), not by tags: a message is
the hex of its bytes (iceoryx2's own layout), a Latest is [value, t_ns,
changed], an Event set is a sorted list of ids, a request is
[client, seq, message]. Bytes are only meaningful with the layout they were
written with: the header holds every message type's schema hash
(larry.idl.generator), and replay refuses a recording whose layouts have changed.
"""

import json
from collections.abc import Mapping
from enum import IntEnum
from pathlib import Path
from typing import IO, Any, cast, final

from larry.system.config import Resolved
from larry.system.graph import Instance
from larry.runtime.runner import StepRecord
from larry.core.message import Message
from larry.core.ports import (
    EventIn,
    EventOut,
    Incoming,
    InSpec,
    Latest,
    Outgoing,
    OutSpec,
    Reply,
    ReplyIn,
    ReplyOut,
    RequestId,
    RequestIn,
    RequestOut,
    Response,
    StateIn,
    StateOut,
    StreamIn,
    StreamOut,
    wake_at_field,
)
from larry.runtime.remote import decode_activation, encode_activation
from larry.core.triggers import Activation

type Json = Any
"""A value that `json.dumps` accepts (or `json.loads` returns)."""


def _msg(m: Message) -> str:
    """A message as the hex of its bytes."""
    return bytes(m).hex()


def _unmsg[M: Message](type_: type[M], s: object) -> M:
    """The inverse of `_msg`, for message type `type_`."""
    return type_.from_buffer_copy(bytes.fromhex(str(s)))


def encode_value(spec: InSpec | OutSpec, value: object) -> Json:
    """One port's value -> JSON, by the port's spec (encodings: see the module docstring)."""
    match spec:
        case StreamIn() | StreamOut():
            return [_msg(m) for m in cast(tuple[Message, ...], value)]
        case StateIn():
            v = cast(Latest[Message], value)
            return [None if v.value is None else _msg(v.value), v.t_ns, v.changed]
        case StateOut():
            return None if value is None else _msg(cast(Message, value))
        case EventIn() | EventOut():
            return sorted(int(i) for i in cast(frozenset[IntEnum], value))
        case RequestIn():
            return [[r.id.client, r.id.seq, _msg(r.request)] for r in cast(tuple[Incoming[Message], ...], value)]
        case ReplyOut():
            return [[r.to.client, r.to.seq, _msg(r.response)] for r in cast(tuple[Reply[Message], ...], value)]
        case RequestOut():
            return [[r.seq, _msg(r.request)] for r in cast(tuple[Outgoing[Message], ...], value)]
        case ReplyIn():
            return [[r.seq, _msg(r.response)] for r in cast(tuple[Response[Message], ...], value)]


def decode_value(spec: InSpec | OutSpec, j: Json) -> object:
    """JSON -> one port's value: the inverse of encode_value."""
    match spec:
        case StreamIn() | StreamOut():
            return tuple(_unmsg(spec.type, m) for m in j)
        case StateIn():
            value, t_ns, changed = j
            return Latest(None if value is None else _unmsg(spec.type, value), t_ns, bool(changed))
        case StateOut():
            return None if j is None else _unmsg(spec.type, j)
        case EventIn() | EventOut():
            return frozenset(spec.type(i) for i in j)
        case RequestIn():
            return tuple(Incoming(RequestId(c, s), _unmsg(spec.request, m)) for c, s, m in j)
        case ReplyOut():
            return tuple(Reply(RequestId(c, s), _unmsg(spec.type, m)) for c, s, m in j)
        case RequestOut():
            return tuple(Outgoing(s, _unmsg(spec.request, m)) for s, m in j)
        case ReplyIn():
            return tuple(Response(s, _unmsg(spec.type, m)) for s, m in j)


def encode_inputs(instance: Instance, inputs: object) -> dict[str, Json]:
    """A node's Inputs object -> {port: JSON}. The recorder calls it for each step."""
    return {port: encode_value(spec, getattr(inputs, port)) for port, spec in instance.inputs.items()}


def decode_inputs(instance: Instance, j: Mapping[str, Json]) -> object:
    """{port: JSON} -> the node's Inputs object, as the step saw it. Replay calls it for each step."""
    return instance.node_type.inputs(**{port: decode_value(spec, j[port]) for port, spec in instance.inputs.items()})


def encode_outputs(instance: Instance, outputs: object) -> dict[str, Json]:
    """A node's Outputs object -> {field: JSON}, including the WakeAt field (a plain int or None).

    The recorder calls it for each step; replay calls it on the replayed
    outputs and compares the two dicts.
    """
    out = {port: encode_value(spec, getattr(outputs, port)) for port, spec in instance.outputs.items()}
    if (wake := wake_at_field(instance.node_type.outputs)) is not None:
        out[wake] = getattr(outputs, wake)
    return out


@final
class Recorder:
    """An OnStep hook (larry.runtime.runner) that appends each step to `path`.

    The node process (larry.runtime.proc) creates one for `--record`; the
    in-process sim (larry.runtime.launch, `--local`) creates one per node.
    It writes the header line at once and flushes after every line, so a
    recording survives a crash up to the last step.
    """

    __slots__ = ("_instance", "_file")

    def __init__(self, path: Path, instance: Instance, cfg: Resolved) -> None:
        self._instance = instance
        self._file: IO[str] = path.open("w")
        self._line({"node": instance.name, "config": cfg.data, "config_hash": cfg.hash, "schema_hashes": cfg.schema_hashes()})

    def _line(self, d: Mapping[str, Json]) -> None:
        """Append one JSON line and flush."""
        _ = self._file.write(json.dumps(d, separators=(",", ":"), allow_nan=False) + "\n")
        self._file.flush()

    def __call__(self, r: StepRecord) -> None:
        """Record one step. The runner calls it after each `step`, before the commit."""
        self._line({
            "act": encode_activation(r.act),
            "inputs": encode_inputs(self._instance, r.inputs),
            "outputs": encode_outputs(self._instance, r.outputs),
        })  # fmt: skip


@final
class Recording:
    """A recording file, read back: the header fields, then every step.

    Replay (larry.record.replay) reads one per `.rec` file. Each step is
    (activation, inputs JSON, outputs JSON); the JSON is decoded only when
    replay needs it, because decoding needs the node's port specs.
    """

    __slots__ = ("node", "config", "config_hash", "schema_hashes", "steps")

    def __init__(self, path: Path) -> None:
        with path.open() as f:
            head: dict[str, Json] = json.loads(f.readline())
            self.node: str = head["node"]
            self.config: dict[str, Json] = head["config"]
            self.config_hash: str = head["config_hash"]
            self.schema_hashes: dict[str, str] = head["schema_hashes"]
            self.steps: list[tuple[Activation, dict[str, Json], dict[str, Json]]] = []
            for line in f:
                d: dict[str, Json] = json.loads(line)
                self.steps.append((decode_activation(d["act"]), d["inputs"], d["outputs"]))
