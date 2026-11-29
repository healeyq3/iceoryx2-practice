"""Configuration: TOML -> checked graph, overlays, and the deployment artifact."""

import itertools
import json
from pathlib import Path
from typing import Any

import pytest

from larry import messages
from larry.config import ConfigError, load, load_artifact, merge, resolve
from larry.nodes.emergency_brake import EmergencyBrake

CONFIGS = Path(__file__).resolve().parents[1] / "configs"
BASE = CONFIGS / "larry.toml"
OVERLAYS = sorted(p for p in CONFIGS.glob("*.toml") if p != BASE)


# --- the CI half of the pipeline: every shipped config is valid -------------------


@pytest.mark.parametrize(
    "overlays",
    [combo for n in range(len(OVERLAYS) + 1) for combo in itertools.combinations(OVERLAYS, n)],
    ids=lambda c: "+".join(p.stem for p in c) or "base",
)
def test_every_config_combination_is_valid_in_any_order(overlays: tuple[Path, ...]) -> None:
    # Shipped overlays commute: the result does not depend on the order they are
    # given in, so no file name has to sort before another (`requires` orders them).
    assert load(BASE, *overlays).hash == load(BASE, *reversed(overlays)).hash


def write(path: Path, text: str) -> Path:
    path.write_text(text)
    return path


def test_requires_applies_the_required_overlay_first_and_once(tmp_path: Path) -> None:
    a = write(tmp_path / "a.toml", "[run]\nperiod_ms = 50\ntransport = 'zmq'\n")
    b = write(tmp_path / "b.toml", "[overlay]\nrequires = ['a.toml']\n[run]\nperiod_ms = 20\n")
    cfg = load(BASE, b, a)
    assert (cfg.run.period_ms, cfg.run.transport) == (20, "zmq")  # a, then b; a not applied again
    assert cfg.sources == (str(BASE), str(a), str(b))
    assert "overlay" not in cfg.data  # meta, not config


@pytest.mark.parametrize(
    "a_text,match",
    [
        ("[overlay]\nrequires = ['b.toml']\n", r"overlay\.requires: cycle"),
        ("[overlay]\nrequires = ['nope.toml']\n", r"nope\.toml"),
        ("[overlay]\nrequires = 'b.toml'\n", r"expected a list of file names"),
        ("[overlay]\nextends = ['b.toml']\n", r"overlay: unknown keys \['extends'\]"),
    ],
)
def test_requires_errors(tmp_path: Path, a_text: str, match: str) -> None:
    a = write(tmp_path / "a.toml", a_text)
    write(tmp_path / "b.toml", "[overlay]\nrequires = ['a.toml']\n")
    with pytest.raises(ConfigError, match=match):
        load(BASE, a)


def test_base_config_builds_the_expected_graph() -> None:
    cfg = load(BASE)
    assert [i.name for i in cfg.graph.instances] == ["ultrasonic_sensor", "emergency_brake"]
    assert cfg.graph.instance("emergency_brake").node == EmergencyBrake(threshold_m=5.0)
    assert (cfg.run.transport, cfg.run.period_ns) == ("iceoryx2", 100_000_000)


# --- errors name the exact place ----------------------------------------------------


def base_with(override: dict[str, Any]) -> Any:
    return load(BASE, override=override)


@pytest.mark.parametrize(
    "override,match",
    [
        ({"nodes": {"emergency_brake": {"params": {"treshold_m": 4.0}}}}, r"nodes\.emergency_brake\.params: unknown params \['treshold_m'\]"),
        ({"nodes": {"emergency_brake": {"params": {"threshold_m": "4"}}}}, r"threshold_m: expected float, got str"),
        ({"nodes": {"emergency_brake": {"params": {"threshold_m": True}}}}, r"threshold_m: expected float, got bool"),
        ({"nodes": {"ultrasonic_sensor": {"params": {"seed": 1.5}}}}, r"seed: expected int, got float"),
        ({"nodes": {"emergency_brake": {"kind": "safety.nope"}}}, r"unknown kind 'safety.nope'"),
        ({"nodes": {"emergency_brake": {"colour": "red"}}}, r"nodes\.emergency_brake: unknown keys \['colour'\]"),
        ({"services": {"distance_to_obstacle": {"stream": "larry::Nope"}}}, r"unknown message 'larry::Nope'"),
        ({"services": {"x": {"stream": "larry::Distance", "event": "larry::DistanceEvent"}}}, r"exactly one of"),
        ({"run": {"transport": "carrier_pigeon"}}, r"run\.transport"),
        ({"run": {"period_ms": 0}}, r"run\.period_ms"),
        ({"nodes": {"emergency_brake": {"wiring": {"distance": "distance_to_obstacel"}}}}, r"graph: .*unknown service 'distance_to_obstacel'"),
        ({"extra": {}}, r"config: unknown keys \['extra'\]"),
    ],
)
def test_errors(override: dict[str, Any], match: str) -> None:
    with pytest.raises(ConfigError, match=match):
        base_with(override)


def test_int_is_accepted_for_float_param() -> None:
    cfg = base_with({"nodes": {"emergency_brake": {"params": {"threshold_m": 4}}}})
    assert cfg.graph.instance("emergency_brake").node == EmergencyBrake(threshold_m=4.0)


# --- overlay rules -----------------------------------------------------------------------


def test_overlay_merges_tables_and_replaces_values() -> None:
    merged = merge({"run": {"transport": "iceoryx2", "period_ms": 100}}, {"run": {"transport": "zmq"}})
    assert merged == {"run": {"transport": "zmq", "period_ms": 100}}


def test_changing_kind_replaces_params_and_wiring() -> None:
    base = {"nodes": {"n": {"kind": "a", "params": {"x": 1}, "wiring": {"p": "s"}}}}
    merged = merge(base, {"nodes": {"n": {"kind": "b", "params": {"y": 2}}}})
    assert merged == {"nodes": {"n": {"kind": "b", "params": {"y": 2}}}}  # x and wiring dropped


def test_same_kind_merges_params() -> None:
    base = {"nodes": {"n": {"kind": "a", "params": {"x": 1, "y": 1}}}}
    assert merge(base, {"nodes": {"n": {"params": {"y": 2}}}})["nodes"]["n"]["params"] == {"x": 1, "y": 2}


def test_disabling_a_node_is_checked_like_any_graph() -> None:
    # Removing the sensor leaves the brake reading services nobody writes.
    with pytest.raises(ConfigError, match="nothing writes it"):
        base_with({"nodes": {"ultrasonic_sensor": {"enabled": False}}})
    cfg = base_with({"nodes": {"emergency_brake": {"enabled": False}}})
    assert [i.name for i in cfg.graph.instances] == ["ultrasonic_sensor"]


# --- the run half of the pipeline: the artifact -----------------------------------------------


def write_artifact(tmp_path: Path) -> Path:
    path = tmp_path / "larry.json"
    path.write_text(json.dumps(load(BASE).artifact()))
    return path


def test_artifact_round_trip(tmp_path: Path) -> None:
    cfg = load_artifact(write_artifact(tmp_path))
    assert cfg.hash == load(BASE).hash
    assert [i.node for i in cfg.graph.instances] == [i.node for i in load(BASE).graph.instances]


def test_artifact_tampering_is_detected(tmp_path: Path) -> None:
    path = write_artifact(tmp_path)
    art = json.loads(path.read_text())
    art["config"]["nodes"]["emergency_brake"]["params"]["threshold_m"] = 0.1
    path.write_text(json.dumps(art))
    with pytest.raises(ConfigError, match="config hash mismatch"):
        load_artifact(path)


def test_artifact_from_other_message_schemas_is_rejected(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    path = write_artifact(tmp_path)
    monkeypatch.setattr(messages.Distance, "SCHEMA_HASH", "0000000000000000")  # as if the IDL changed
    with pytest.raises(ConfigError, match="message schemas differ"):
        load_artifact(path)


def test_hash_ignores_key_order() -> None:
    data = json.loads(json.dumps(load(BASE).data))
    shuffled = {k: data[k] for k in reversed(list(data))}
    assert resolve(shuffled).hash == load(BASE).hash
