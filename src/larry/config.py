"""Configuration: TOML files -> a checked Graph, and the resolved artifact for deployment.

Two phases (docs/config.md):

  check (CI / deploy):   base.toml + overlays  -> merge -> validate -> resolved.json
  run   (on the unit):   resolved.json -> verify hashes -> Graph (re-validated: ~35 us)

    uv run python -m larry.config check configs/larry.toml -O configs/zmq.toml -o build/larry.json

Overlay rules: tables merge, other values replace. An overlay may name the
overlays it builds on (`[overlay] requires = ["sim.toml"]`, relative to its own
directory); `load` applies those first, each file once. If an overlay sets a node's
`kind`, that node's `params` and `wiring` are replaced, not merged (the base
implementation's params mean nothing to a different implementation).
`enabled = false` removes a node.

Node packages: `larry.nodes` is always loaded. A config may ask for more with
`[run] node_packages = ["fakes.nodes"]`. Each must be in `NODE_PACKAGES`, an
allowlist in code, so a config still cannot import arbitrary modules. A node's
`kind` must come from a package that this config loads. So the result does not
depend on what else the process happens to have imported, and a deployment
config that does not name `fakes.nodes` cannot run a fake.
"""

import argparse
import copy
import dataclasses
import importlib
import hashlib
import json
import sys
import tomllib
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any, get_type_hints

from larry import messages
from larry.graph import Event, Graph, GraphError, Instance, Service, Stream
from larry.registry import kinds

ARTIFACT_FORMAT = 1
TRANSPORTS = ("iceoryx2", "zmq", "memory")

# Node packages a config may load ([run].node_packages). larry names them as
# strings and imports one only when a config asks for it: nothing in larry
# imports `fakes` otherwise. Importing a package registers its kinds.
CORE_NODE_PACKAGE = "larry.nodes"
NODE_PACKAGES = (CORE_NODE_PACKAGE, "fakes.nodes")

type Table = dict[str, Any]


class ConfigError(ValueError):
    pass


# --- merge ----------------------------------------------------------------------


def merge(base: Mapping[str, Any], overlay: Mapping[str, Any]) -> Table:
    """Deep-merge `overlay` over `base` (see module docstring for the rules)."""
    out: Table = copy.deepcopy(dict(base))
    for key, value in overlay.items():
        if key == "nodes" and isinstance(value, Mapping):
            nodes: Table = out.setdefault("nodes", {})
            for name, node in value.items():  # pyright: ignore[reportUnknownVariableType]
                old: Table = nodes.get(name, {})
                if isinstance(node, Mapping) and "kind" in node and node["kind"] != old.get("kind"):
                    old = {k: v for k, v in old.items() if k not in ("params", "wiring")}
                nodes[name] = merge(old, node) if isinstance(node, Mapping) else node  # pyright: ignore[reportUnknownArgumentType]
        elif isinstance(value, Mapping) and isinstance(out.get(key), Mapping):
            out[key] = merge(out[key], value)  # pyright: ignore[reportUnknownArgumentType]
        else:
            out[key] = copy.deepcopy(value)
    return out


# --- validation -------------------------------------------------------------------


def _expect_keys(where: str, table: Mapping[str, Any], allowed: set[str], required: set[str] = set()) -> None:
    if unknown := sorted(set(table) - allowed):
        raise ConfigError(f"{where}: unknown keys {unknown}; allowed: {sorted(allowed)}")
    if missing := sorted(required - set(table)):
        raise ConfigError(f"{where}: missing keys {missing}")


def _table(where: str, value: Any) -> Table:
    if not isinstance(value, dict):
        raise ConfigError(f"{where}: expected a table, got {type(value).__name__}")
    return value  # pyright: ignore[reportUnknownVariableType]


@dataclass(frozen=True)
class RunConfig:
    transport: str = "iceoryx2"
    period_ms: int = 100
    node_packages: tuple[str, ...] = ()

    @property
    def packages(self) -> tuple[str, ...]:
        """Every node package this config loads (larry.nodes first)."""
        return (CORE_NODE_PACKAGE, *(p for p in self.node_packages if p != CORE_NODE_PACKAGE))

    @property
    def period_ns(self) -> int:
        return self.period_ms * 1_000_000


def _run_config(data: Table) -> RunConfig:
    run = _table("run", data.get("run", {}))
    _expect_keys("run", run, {"transport", "period_ms", "node_packages"})
    packages: Any = run.get("node_packages", [])
    if not isinstance(packages, list) or not all(isinstance(p, str) for p in packages):  # pyright: ignore[reportUnknownVariableType]
        raise ConfigError(f"run.node_packages: expected a list of strings, got {packages!r}")
    for p in packages:  # pyright: ignore[reportUnknownVariableType]
        if p not in NODE_PACKAGES:
            raise ConfigError(f"run.node_packages: {p!r} is not an allowed node package; allowed: {list(NODE_PACKAGES)}")
    fields: Table = {**run, "node_packages": tuple(packages)}  # pyright: ignore[reportUnknownArgumentType]
    cfg = RunConfig(**fields)
    if cfg.transport not in TRANSPORTS:
        raise ConfigError(f"run.transport: {cfg.transport!r} is not one of {list(TRANSPORTS)}")
    if not isinstance(cfg.period_ms, int) or isinstance(cfg.period_ms, bool) or cfg.period_ms <= 0:
        raise ConfigError(f"run.period_ms: must be a positive integer, got {cfg.period_ms!r}")
    return cfg


def _services(data: Table) -> dict[str, Service]:
    out: dict[str, Service] = {}
    for name, spec in _table("services", data.get("services", {})).items():
        where = f"services.{name}"
        spec = _table(where, spec)
        _expect_keys(where, spec, {"stream", "event"})
        if len(spec) != 1:
            raise ConfigError(f"{where}: give exactly one of 'stream' or 'event'")
        if "stream" in spec:
            if spec["stream"] not in messages.REGISTRY:
                raise ConfigError(f"{where}.stream: unknown message {spec['stream']!r}; known: {sorted(messages.REGISTRY)}")
            out[name] = Stream(messages.REGISTRY[spec["stream"]])
        else:
            if spec["event"] not in messages.EVENT_REGISTRY:
                raise ConfigError(f"{where}.event: unknown event type {spec['event']!r}; known: {sorted(messages.EVENT_REGISTRY)}")
            out[name] = Event(messages.EVENT_REGISTRY[spec["event"]])
    return out


_SCALARS: dict[type, tuple[type, ...]] = {int: (int,), float: (float, int), str: (str,), bool: (bool,)}


def _params(where: str, cls: type, params: Table) -> Table:
    """Check params against the node's dataclass fields: names, types, required."""
    settable = {f.name: f for f in dataclasses.fields(cls) if f.init and f.name != "name"}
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


def _in_package(cls: type, packages: tuple[str, ...]) -> bool:
    return any(cls.__module__ == p or cls.__module__.startswith(p + ".") for p in packages)


def _instances(data: Table, packages: tuple[str, ...]) -> tuple[Instance, ...]:
    for p in packages:  # each is allowlisted (_run_config)
        importlib.import_module(p)  # registers its node kinds
    registry = {k: c for k, c in kinds().items() if _in_package(c, packages)}
    out: list[Instance] = []
    for name, node in _table("nodes", data.get("nodes", {})).items():
        where = f"nodes.{name}"
        node = _table(where, node)
        _expect_keys(where, node, {"kind", "params", "wiring", "enabled"}, {"kind"})
        if node.get("enabled", True) is False:
            continue
        if node["kind"] not in registry:
            hint = ""
            if (other := kinds().get(node["kind"])) is not None:
                hint = f" (defined in {other.__module__}, a package this config does not load; see [run].node_packages)"
            raise ConfigError(f"{where}.kind: unknown kind {node['kind']!r}{hint}; registered: {sorted(registry)}")
        cls = registry[node["kind"]]
        params = _params(f"{where}.params", cls, _table(f"{where}.params", node.get("params", {})))
        wiring = _table(f"{where}.wiring", node.get("wiring", {}))
        node_ = cls(name=name, **params)  # pyright: ignore[reportCallIssue]  # every final node has `name` (AbstractNode)
        out.append(Instance(node_, {str(k): str(v) for k, v in wiring.items()}))
    return tuple(out)


# --- resolved config and artifact ------------------------------------------------------


def _canonical(data: Table) -> str:
    return json.dumps(data, sort_keys=True, separators=(",", ":"))


@dataclass(frozen=True)
class Resolved:
    """A merged, validated configuration."""

    data: Table
    run: RunConfig
    graph: Graph
    sources: tuple[str, ...]
    links: Mapping[str, "Link"] = dataclasses.field(default_factory=dict[str, "Link"])

    @property
    def hash(self) -> str:
        return hashlib.sha256(_canonical(self.data).encode()).hexdigest()[:16]

    def schema_hashes(self) -> dict[str, str]:
        """Schema hash of every message type the services carry (larry.idl)."""
        out: dict[str, str] = {}
        for service in self.graph.services.values():
            if isinstance(service, Stream):
                out[service.type.type_name()] = getattr(service.type, "SCHEMA_HASH")
        return dict(sorted(out.items()))

    def artifact(self) -> Table:
        return {
            "format": ARTIFACT_FORMAT,
            "config_hash": self.hash,
            "schema_hashes": self.schema_hashes(),
            "sources": list(self.sources),
            "config": self.data,
        }


@dataclass(frozen=True)
class Link:
    """A service that leaves this computer (docs/bridges.md): MAVLink frames over
    UDP. Its writer sends to `address`; its reader binds it. `loss` > 0 emulates a
    lossy link on the writer side, seeded by `seed` (reproducible in lockstep)."""

    host: str
    port: int
    loss: float = 0.0
    seed: int = 0


def _links(data: Table, services: Mapping[str, Service]) -> dict[str, Link]:
    out: dict[str, Link] = {}
    for name, spec in _table("links", data.get("links", {})).items():
        where = f"links.{name}"
        spec = _table(where, spec)
        _expect_keys(where, spec, {"udp", "loss", "seed"}, {"udp"})
        service = services.get(name)
        if not isinstance(service, Stream) or service.type is not messages.MavlinkFrame:
            raise ConfigError(f"{where}: a link must be a declared stream service of larry::MavlinkFrame")
        host, sep, port = str(spec["udp"]).rpartition(":")
        if not sep or not host or not port.isdigit() or not 0 < int(port) < 65_536:
            raise ConfigError(f"{where}.udp: expected 'host:port', got {spec['udp']!r}")
        loss, seed = spec.get("loss", 0.0), spec.get("seed", 0)
        if isinstance(loss, bool) or not isinstance(loss, (int, float)) or not 0.0 <= loss <= 1.0:
            raise ConfigError(f"{where}.loss: expected a probability in [0, 1], got {loss!r}")
        if isinstance(seed, bool) or not isinstance(seed, int):
            raise ConfigError(f"{where}.seed: expected int, got {seed!r}")
        out[name] = Link(host, int(port), float(loss), seed)
    addresses = [(lk.host, lk.port) for lk in out.values()]
    if dupes := sorted({f"{h}:{p}" for h, p in addresses if addresses.count((h, p)) > 1}):
        raise ConfigError(f"links: address used by more than one link: {dupes}")
    return out


def resolve(data: Table, sources: tuple[str, ...] = ()) -> Resolved:
    _expect_keys("config", data, {"run", "services", "nodes", "links"})
    run = _run_config(data)
    services = _services(data)
    try:
        graph = Graph(services, _instances(data, run.packages))
    except GraphError as e:
        raise ConfigError(f"graph: {e}") from e
    except TypeError as e:  # e.g. a node's declared ports are malformed
        raise ConfigError(str(e)) from e
    return Resolved(data, run, graph, sources, _links(data, services))


def _read(path: Path) -> tuple[Table, tuple[Path, ...]]:
    """One TOML file -> (its config tables, the files it requires)."""
    try:
        data = tomllib.loads(path.read_text())
    except (OSError, tomllib.TOMLDecodeError) as e:
        raise ConfigError(f"{path}: {e}") from e
    meta = _table(f"{path}: overlay", data.pop("overlay", {}))
    _expect_keys(f"{path}: overlay", meta, {"requires"})
    requires: Any = meta.get("requires", [])
    if not isinstance(requires, list) or not all(isinstance(r, str) for r in requires):  # pyright: ignore[reportUnknownVariableType]
        raise ConfigError(f"{path}: overlay.requires: expected a list of file names, got {requires!r}")
    return data, tuple(path.parent / r for r in requires)  # pyright: ignore[reportUnknownArgumentType, reportUnknownVariableType]


def expand(paths: tuple[Path, ...]) -> list[tuple[Path, Table]]:
    """Files in apply order: each after the files it requires, each once (docs/config.md §2)."""
    out: dict[Path, tuple[Path, Table]] = {}  # resolved path -> (path as given, tables)

    def visit(path: Path, chain: tuple[Path, ...]) -> None:
        key = path.resolve()
        if key in chain:
            raise ConfigError(f"overlay.requires: cycle {' -> '.join(p.name for p in (*chain, key))}")
        if key in out:
            return
        data, requires = _read(path)
        for r in requires:
            visit(r, (*chain, key))
        out[key] = (path, data)

    for p in paths:
        visit(p, ())
    return list(out.values())


def load(base: Path, *overlays: Path, override: Mapping[str, Any] | None = None) -> Resolved:
    """Load a base TOML, apply overlays in order (each after the overlays it
    `requires`), then an optional in-code override."""
    return apply({}, (base, *overlays), override)


def apply(data: Table, overlays: tuple[Path, ...], override: Mapping[str, Any] | None = None, sources: tuple[str, ...] = ()) -> Resolved:
    """`data` (a merged config, e.g. a recording's), then overlays (each after the
    files it `requires`), then an optional in-code override."""
    files = expand(overlays)
    for _, table in files:
        data = merge(data, table)
    if override:
        data = merge(data, override)
    return resolve(data, (*sources, *(str(p) for p, _ in files)))


def from_artifact(art: Mapping[str, Any], where: str) -> Resolved:
    """A resolved artifact (from `check`, or held by a recording), verified against this code."""
    if art.get("format") != ARTIFACT_FORMAT:
        raise ConfigError(f"{where}: artifact format {art.get('format')!r}, expected {ARTIFACT_FORMAT}")
    resolved = resolve(art["config"], tuple(art.get("sources", [])))
    if resolved.hash != art["config_hash"]:
        raise ConfigError(f"{where}: config hash mismatch (artifact edited or corrupted)")
    if resolved.schema_hashes() != art["schema_hashes"]:
        raise ConfigError(
            f"{where}: message schemas differ from the ones it was checked against; rerun `larry.config check`. "
            f"artifact={art['schema_hashes']} code={resolved.schema_hashes()}"
        )
    return resolved


def load_artifact(path: Path) -> Resolved:
    """Load a resolved artifact (from `check`), verifying it matches this code."""
    return from_artifact(json.loads(path.read_text()), str(path))


def main() -> None:
    parser = argparse.ArgumentParser(description="Check a Larry configuration and write the resolved artifact.")
    sub = parser.add_subparsers(dest="cmd", required=True)
    check = sub.add_parser("check")
    check.add_argument("base", type=Path)
    check.add_argument("-O", "--overlay", type=Path, action="append", default=[])
    check.add_argument("-o", "--output", type=Path, help="write the resolved artifact (JSON) here")
    args = parser.parse_args()

    try:
        resolved = load(args.base, *args.overlay)
    except ConfigError as e:
        sys.exit(f"invalid config: {e}")
    print(f"ok: {len(resolved.graph.instances)} nodes, {len(resolved.graph.services)} services, "
          f"transport={resolved.run.transport}, period={resolved.run.period_ms} ms, hash={resolved.hash}")
    for inst in resolved.graph.instances:
        print(f"  {inst.name:20s} {type(inst.node).__name__}")
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(resolved.artifact(), indent=2, sort_keys=True) + "\n")
        print(f"wrote {args.output}")


if __name__ == "__main__":
    main()
