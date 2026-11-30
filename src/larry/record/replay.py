"""Replay (R-N-05): feed a node its recorded inputs; its outputs must match exactly.

    uv run larry replay build/rec                       # every node in the directory
    uv run larry replay build/rec --set emergency_brake.threshold_m=7   # what if?

Replay is the step function applied to the record (larry.record.recording): the
node is built from the recorded config (after checking that every message
layout is still the recorded one), makes a fresh node, and steps it with
each recorded activation and inputs. No transport, no clock, no other node:
a real-time run (not deterministic) replays exactly, because its
nondeterminism (arrival times, order) is in the record.

`--set NODE.PARAM=VALUE` changes a parameter first. The outputs then match
until the change matters; the report names the first step that differs.
This is "what if", not replay of the whole system: the other nodes do not
react to the changed outputs (their inputs are recorded).
"""

import argparse
import importlib
import json
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any, final

from larry.core.clock import NS_PER_S
from larry.core.node import wake_at_ns_of
from larry.system.config import ConfigError, merge, resolve
from larry.record.recording import Recording, decode_inputs, decode_value, encode_outputs


@final
@dataclass(frozen=True, slots=True)
class Difference:
    """The first output that replay produced differently from the recording."""

    step: int
    """The index of the step in the recording (0: the first)."""
    t_ns: int
    """Nanoseconds since the recording's first step."""
    port: str
    """What differs: an output port, or `wake_at_ns()` (the node's wake-up request)."""
    recorded: str
    """The recorded value, decoded (repr)."""
    replayed: str
    """The replayed value, decoded (repr)."""


@final
@dataclass(frozen=True, slots=True)
class ReplayResult:
    """The outcome of replaying one node's recording."""

    node: str
    steps: int
    """Steps replayed: all of them, or up to and including the first difference."""
    first_difference: Difference | None
    """None: every output matched."""


def replay(rec: Recording, params: dict[str, Any] | None = None) -> ReplayResult:
    """Rebuild the recorded node, step it on the recorded activations and inputs, and compare its outputs.

    `params` overrides the node's recorded params ("what if"). Stops at the
    first difference. Raises ConfigError if a message layout changed since the
    recording (the recorded bytes would be unreadable).
    """
    data = rec.config if not params else merge(rec.config, {"nodes": {rec.node: {"params": params}}})
    resolved = resolve(data)
    if (now := resolved.schema_hashes()) != rec.schema_hashes:
        changed = sorted(k for k in now.keys() | rec.schema_hashes.keys() if now.get(k) != rec.schema_hashes.get(k))
        raise ConfigError(f"{rec.node}: message layouts changed since recording: {changed}; the recorded bytes cannot be read")
    instance = resolved.graph.instance(rec.node)
    node = instance.make()
    t0_ns = rec.steps[0][0].t_ns if rec.steps else 0
    for k, (act, inputs, recorded, recorded_wake_ns) in enumerate(rec.steps):
        outputs = node.step(decode_inputs(instance, inputs), act)
        replayed = encode_outputs(instance, outputs)
        for port, spec in instance.outputs.items():
            if replayed[port] != recorded[port]:
                shown = (repr(decode_value(spec, recorded[port])), repr(decode_value(spec, replayed[port])))
                return ReplayResult(rec.node, k + 1, Difference(k, act.t_ns - t0_ns, port, *shown))
        if (wake_ns := wake_at_ns_of(node)) != recorded_wake_ns:
            return ReplayResult(rec.node, k + 1, Difference(k, act.t_ns - t0_ns, "wake_at_ns()", repr(recorded_wake_ns), repr(wake_ns)))
    return ReplayResult(rec.node, len(rec.steps), None)


def _parse_set(items: list[str]) -> dict[str, dict[str, Any]]:
    """`--set NODE.PARAM=VALUE` items -> {node: {param: value}}.

    VALUE is parsed as JSON, so a string needs quotes. "" and "nan" stay strings.
    """
    out: dict[str, dict[str, Any]] = {}
    for item in items:
        key, sep, value = item.partition("=")
        node, dot, param = key.partition(".")
        if not sep or not dot:
            raise SystemExit(f"--set wants NODE.PARAM=VALUE, got {item!r}")
        parsed: Any = json.loads(value) if value not in ("", "nan") else value
        out.setdefault(node, {})[param] = parsed
    return out


def main(argv: list[str] | None = None) -> None:
    """`larry replay`: replay every `.rec` file of a directory and print one line per node.

    Exits 1 if a node differs, unless `--set` was given (then a difference is the expected answer).
    """
    parser = argparse.ArgumentParser(prog="larry replay", description="Replay recorded nodes and check their outputs.")
    parser.add_argument("directory", type=Path, help="a --record directory of larry.runtime.launch (one .rec per node)")
    parser.add_argument("--set", action="append", default=[], metavar="NODE.PARAM=VALUE", help="what if (repeatable)")
    parser.add_argument("--import", dest="imports", action="append", default=[], help="extra node-kind modules")
    args = parser.parse_args(argv)
    for module in args.imports:
        _ = importlib.import_module(module)
    changes = _parse_set(args.set)
    failed = 0
    for path in sorted(args.directory.glob("*.rec")):
        rec = Recording(path)
        try:
            result = replay(rec, changes.get(rec.node))
        except ConfigError as e:
            sys.exit(f"{path}: {e}")
        diff = result.first_difference
        if diff is None:
            print(f"{rec.node:18s} {result.steps:6d} steps  identical")
            continue
        failed += 1
        print(f"{rec.node:18s} differs at step {diff.step} (t={diff.t_ns / NS_PER_S:.3f} s), port {diff.port!r}:")
        print(f"    recorded {diff.recorded[:240]}")
        print(f"    replayed {diff.replayed[:240]}")
    sys.exit(1 if failed and not changes else 0)

