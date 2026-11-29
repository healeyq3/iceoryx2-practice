"""Configuration: TOML files -> a checked Graph, and the resolved artifact for deployment.

Two phases (docs/config.md):

  check (CI / deploy):   base.toml + overlays  -> merge -> validate -> resolved.json
  run   (on the unit):   resolved.json -> verify hashes -> Graph (re-validated: ~35 us)

    uv run larry check configs/larry.toml -O configs/sim.toml -o build/larry.json

Overlay rules: tables merge, other values replace. If an overlay sets a node's
`kind`, that node's `params` and `wiring` are replaced, not merged (the base
implementation's params mean nothing to a different implementation).
`enabled = false` removes a node.
"""

import argparse
import copy
import importlib
import dataclasses
import hashlib
import json
import sys
import tomllib
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any, cast, get_type_hints

import larry.nodes  # noqa: F401  # pyright: ignore[reportUnusedImport]  # importing registers every node kind
from larry import messages
from larry.core.message import Message
from larry.system.graph import EventService, Graph, GraphError, Instance, Link, RequestService, Service, StateService, StreamService
from larry.core.registry import kinds

ARTIFACT_FORMAT = 1
"""The artifact's `format` field. Bump it when the artifact's shape changes."""

# Packages whose node kinds a config may use (`node_packages = [...]`). An
# allowlist: a config cannot import arbitrary code. larry.nodes is always in.
NODE_PACKAGES = ("larry.nodes", "fakes.nodes")

type Table = dict[str, Any]
"""A TOML table, as `tomllib` returns it."""


class ConfigError(ValueError):
    """An invalid config, overlay or artifact. The message names the location (e.g. `nodes.x.params`)."""


# --- merge ----------------------------------------------------------------------


def _as_table(value: object) -> Table | None:
    """A TOML table (TOML keys are always str), or None for any other value."""
    return cast(Table, value) if isinstance(value, dict) else None


def merge(base: Mapping[str, object], overlay: Mapping[str, object]) -> Table:
    """Deep-merge `overlay` over `base` (see module docstring for the rules). Returns a new table.

    Called by `load` for each file, and by replay (larry.record.replay) for `--set`.
    """
    out: Table = copy.deepcopy(dict(base))
    for key, value in overlay.items():
        table, current = _as_table(value), _as_table(out.get(key))
        # `nodes` is special: a node whose `kind` changes drops its old params and wiring.
        if key == "nodes" and table is not None:
            nodes: Table = current if current is not None else {}
            for name, node in table.items():
                node_table, old = _as_table(node), _as_table(nodes.get(name)) or {}
                if node_table is None:
                    nodes[name] = copy.deepcopy(node)
                    continue
                if "kind" in node_table and node_table["kind"] != old.get("kind"):
                    old = {k: v for k, v in old.items() if k not in ("params", "wiring")}
                nodes[name] = merge(old, node_table)
            out[key] = nodes
        elif table is not None and current is not None:
            out[key] = merge(current, table)
        else:
            out[key] = copy.deepcopy(value)
    return out


# --- validation -------------------------------------------------------------------


def _expect_keys(where: str, table: Mapping[str, Any], allowed: set[str], required: set[str] = set()) -> None:
    """Raise ConfigError on a key not in `allowed`, or a missing key of `required`."""
    if unknown := sorted(set(table) - allowed):
        raise ConfigError(f"{where}: unknown keys {unknown}; allowed: {sorted(allowed)}")
    if missing := sorted(required - set(table)):
        raise ConfigError(f"{where}: missing keys {missing}")


def _table(where: str, value: Any) -> Table:
    """`value` as a table; raise ConfigError if it is not one."""
    if not isinstance(value, dict):
        raise ConfigError(f"{where}: expected a table, got {type(value).__name__}")
    return value  # pyright: ignore[reportUnknownVariableType]


def _message(where: str, name: object) -> type[Message]:
    """The message class for an IDL scoped name ("larry::Distance")."""
    if not isinstance(name, str) or name not in messages.REGISTRY:
        raise ConfigError(f"{where}: unknown message {name!r}; known: {sorted(messages.REGISTRY)}")
    return messages.REGISTRY[name]


def _services(data: Table) -> dict[str, Service]:
    """[services] name = { stream = T } | { state = T } | { event = E } | { request = Q, reply = R }

    Streams and states may add `external = true`: a driver outside the graph writes them.
    """
    out: dict[str, Service] = {}
    for name, spec in _table("services", data.get("services", {})).items():
        where = f"services.{name}"
        spec = _table(where, spec)
        _expect_keys(where, spec, {"stream", "state", "event", "request", "reply", "external"})
        external = spec.get("external", False)
        if not isinstance(external, bool) or (external and not ({"stream", "state"} & set(spec))):
            raise ConfigError(f"{where}.external: true or false, on a stream or state service only")
        match sorted(k for k in spec if k != "external"):
            case ["stream"]:
                out[name] = StreamService(_message(f"{where}.stream", spec["stream"]), external)
            case ["state"]:
                out[name] = StateService(_message(f"{where}.state", spec["state"]), external)
            case ["event"]:
                if spec["event"] not in messages.EVENT_REGISTRY:
                    raise ConfigError(f"{where}.event: unknown enum {spec['event']!r}; known: {sorted(messages.EVENT_REGISTRY)}")
                out[name] = EventService(messages.EVENT_REGISTRY[spec["event"]])
            case ["reply", "request"]:
                out[name] = RequestService(_message(f"{where}.request", spec["request"]), _message(f"{where}.reply", spec["reply"]))
            case _:
                raise ConfigError(f"{where}: give one of stream, state, event, or both request and reply; got {sorted(spec)}")
    return out


# Configurable param type -> the TOML value types it accepts (an int is a valid float).
_SCALARS: dict[type, tuple[type, ...]] = {int: (int,), float: (float, int), str: (str,), bool: (bool,)}


def _params(where: str, cls: type, params: Table) -> Table:
    """Check params against the fields of the node's Params dataclass: names, types, required.

    Returns the params with ints converted to float where the field is a float.
    """
    settable = {f.name: f for f in dataclasses.fields(cls)}
    hints = get_type_hints(cls)
    if unknown := sorted(set(params) - set(settable)):
        raise ConfigError(f"{where}: unknown params {unknown}; {cls.__name__} takes {sorted(settable)}")
    for name, f in settable.items():
        if name not in params:
            if f.default is dataclasses.MISSING and f.default_factory is dataclasses.MISSING:
                raise ConfigError(f"{where}: missing required param {name!r}")
            continue
        value, expected = params[name], hints[name]
        accepted = _SCALARS.get(expected)
        if accepted is None:
            raise ConfigError(f"{where}.{name}: {cls.__name__}.{name} has type {expected}; only int/float/str/bool are configurable")
        if not isinstance(value, accepted) or (expected is not bool and isinstance(value, bool)):
            raise ConfigError(f"{where}.{name}: expected {expected.__name__}, got {type(value).__name__} {value!r}")
    return {k: float(v) if hints[k] is float else v for k, v in params.items()}


def _instances(data: Table) -> tuple[Instance, ...]:
    """One Instance per enabled `[nodes.X]` table: the registered kind, its checked params, and its wiring."""
    registry = kinds()
    out: list[Instance] = []
    for name, node in _table("nodes", data.get("nodes", {})).items():
        where = f"nodes.{name}"
        node = _table(where, node)
        _expect_keys(where, node, {"kind", "params", "wiring", "enabled"}, {"kind"})
        if node.get("enabled", True) is False:
            continue
        if node["kind"] not in registry:
            raise ConfigError(f"{where}.kind: unknown kind {node['kind']!r}; registered: {sorted(registry)}")
        cls = registry[node["kind"]]
        params = _params(f"{where}.params", cls.params_type, _table(f"{where}.params", node.get("params", {})))
        wiring = _table(f"{where}.wiring", node.get("wiring", {}))
        inst = Instance(name, cls, params, {str(k): str(v) for k, v in wiring.items()})
        _ = inst.triggers  # makes a node once: its own checks (__check_init__) run at load
        out.append(inst)
    return tuple(out)


def _address(where: str, value: object) -> tuple[str, int]:
    """A UDP address "host:port" as (host, port). Raises ConfigError."""
    host, sep, port = str(value).rpartition(":") if isinstance(value, str) else ("", "", "")
    if not sep or not host or not port.isdigit() or not 0 < int(port) < 65536:
        raise ConfigError(f"{where}: expected \"host:port\" with a port in 1..65535, got {value!r}")
    return host, int(port)


def _links(data: Table) -> tuple[Link, ...]:
    """One Link per `[links.X]` table: `tx`, `rx` (service names), `bind`, `peer` ("host:port")."""
    out: list[Link] = []
    for name, link in _table("links", data.get("links", {})).items():
        where = f"links.{name}"
        link = _table(where, link)
        _expect_keys(where, link, {"tx", "rx", "bind", "peer"}, {"tx", "rx", "bind", "peer"})
        out.append(Link(name, str(link["tx"]), str(link["rx"]), _address(f"{where}.bind", link["bind"]), _address(f"{where}.peer", link["peer"])))
    return tuple(out)


# --- resolved config and artifact ------------------------------------------------------


def _canonical(data: Table) -> str:
    """The JSON form that `Resolved.hash` hashes: sorted keys, no spaces."""
    return json.dumps(data, sort_keys=True, separators=(",", ":"))


@dataclass(frozen=True)
class Resolved:
    """A merged, validated configuration: what `load`, `load_artifact` and `resolve` return.

    The launcher (larry.runtime.launch) writes its artifact and starts the nodes
    from it; each node process (larry.runtime.proc) loads the artifact again; the
    recorder copies `data` into each recording's header.
    """

    data: Table
    """The merged config (without `[overlay]` tables)."""
    graph: Graph
    sources: tuple[str, ...]
    """The files merged, in load order (for the reader only; not hashed)."""

    @property
    def hash(self) -> str:
        """The first 16 hex digits of SHA-256 over the canonical JSON of `data`."""
        return hashlib.sha256(_canonical(self.data).encode()).hexdigest()[:16]

    def schema_hashes(self) -> dict[str, str]:
        """Schema hash of every message type the services carry (larry.idl.generator)."""
        out: dict[str, str] = {}
        for service in self.graph.services.values():
            match service:
                case StreamService(type=t) | StateService(type=t):
                    out[t.type_name()] = t.SCHEMA_HASH
                case RequestService(request=q, reply=r):
                    out[q.type_name()] = q.SCHEMA_HASH
                    out[r.type_name()] = r.SCHEMA_HASH
                case EventService():
                    pass
        return dict(sorted(out.items()))

    def artifact(self) -> Table:
        """The deployable artifact (JSON-ready): format, config hash, schema hashes, sources, config.

        `load_artifact` reads it back and checks the hashes.
        """
        return {
            "format": ARTIFACT_FORMAT,
            "config_hash": self.hash,
            "schema_hashes": self.schema_hashes(),
            "sources": list(self.sources),
            "config": self.data,
        }


def resolve(data: Table, sources: tuple[str, ...] = ()) -> Resolved:
    """Validate a merged config and build its Graph. Raises ConfigError.

    Imports the `node_packages` it names (from NODE_PACKAGES) first, so their
    kinds are registered. Called by `load`, `load_artifact` and replay.
    """
    _expect_keys("config", data, {"services", "nodes", "links", "node_packages"})
    packages: object = data.get("node_packages", [])
    if not isinstance(packages, list) or any(p not in NODE_PACKAGES for p in cast(list[object], packages)):
        raise ConfigError(f"node_packages: a list from {list(NODE_PACKAGES)}, got {packages!r}")
    for package in cast(list[str], packages):
        _ = importlib.import_module(package)
    try:
        graph = Graph(_services(data), _instances(data), _links(data))
    except GraphError as e:
        raise ConfigError(f"graph: {e}") from e
    except TypeError as e:  # e.g. a node's declared ports are malformed
        raise ConfigError(str(e)) from e
    return Resolved(data, graph, sources)


def _with_requirements(paths: tuple[Path, ...]) -> list[Path]:
    """The files in load order: each overlay's `[overlay] requires` (relative to it) before it, once each."""
    out: list[Path] = []

    def add(path: Path, chain: tuple[Path, ...]) -> None:
        path = path.resolve()
        if path in chain:
            raise ConfigError(f"{path}: overlays require each other in a loop")
        if path in out:
            return
        overlay = _as_table(_read(path).get("overlay")) or {}
        _expect_keys(f"{path}: overlay", overlay, {"requires"})
        requires: object = overlay.get("requires", [])
        if not isinstance(requires, list):
            raise ConfigError(f"{path}: overlay.requires must be a list of file names")
        for name in cast(list[object], requires):
            add(path.parent / str(name), (*chain, path))
        out.append(path)

    for p in paths:
        add(p, ())
    return out


def _read(path: Path) -> Table:
    """Parse one TOML file; raise ConfigError on a syntax error."""
    try:
        return tomllib.loads(path.read_text())
    except tomllib.TOMLDecodeError as e:
        raise ConfigError(f"{path}: {e}") from e


def load(base: Path, *overlays: Path, override: Mapping[str, Any] | None = None) -> Resolved:
    """Load a base TOML, apply overlays in order (each after the files it requires), then an optional override.

    The launcher (larry.runtime.launch) and `larry check` call it. Raises ConfigError.
    """
    data: Table = {}
    files = _with_requirements((base, *overlays))
    for path in files:
        data = merge(data, {k: v for k, v in _read(path).items() if k != "overlay"})
    if override:
        data = merge(data, override)
    return resolve(data, tuple(str(p) for p in files))


def load_artifact(path: Path) -> Resolved:
    """Load a resolved artifact (from `check`), verifying it matches this code.

    Each node process (larry.runtime.proc) calls it at startup. Raises ConfigError
    if the format, the config hash, or a schema hash differs.
    """
    art = json.loads(path.read_text())
    if art.get("format") != ARTIFACT_FORMAT:
        raise ConfigError(f"{path}: artifact format {art.get('format')!r}, expected {ARTIFACT_FORMAT}")
    resolved = resolve(art["config"], tuple(art.get("sources", [])))
    if resolved.hash != art["config_hash"]:
        raise ConfigError(f"{path}: config hash mismatch (artifact edited or corrupted)")
    if resolved.schema_hashes() != art["schema_hashes"]:
        raise ConfigError(
            f"{path}: message schemas differ from the ones it was checked against; rerun `larry.system.config check`. "
            f"artifact={art['schema_hashes']} code={resolved.schema_hashes()}"
        )
    return resolved


def main(argv: list[str] | None = None) -> None:
    """`larry check`: load and validate a config, print its nodes, and optionally write the artifact."""
    parser = argparse.ArgumentParser(prog="larry check", description="Check a Larry configuration and write the resolved artifact.")
    parser.add_argument("base", type=Path)
    parser.add_argument("-O", "--overlay", type=Path, action="append", default=[])
    parser.add_argument("-o", "--output", type=Path, help="write the resolved artifact (JSON) here")
    args = parser.parse_args(argv)

    try:
        resolved = load(args.base, *args.overlay)
    except ConfigError as e:
        sys.exit(f"invalid config: {e}")
    print(f"ok: {len(resolved.graph.instances)} nodes, {len(resolved.graph.services)} services, hash={resolved.hash}")
    for inst in resolved.graph.instances:
        print(f"  {inst.name:20s} {inst.node_type.__name__}")
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(resolved.artifact(), indent=2, sort_keys=True) + "\n")
        print(f"wrote {args.output}")

