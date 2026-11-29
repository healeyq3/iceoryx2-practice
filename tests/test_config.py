"""Configuration: TOML -> checked graph, overlays, artifact round trip (larry.system.config)."""

import json
from pathlib import Path
from typing import Any

import pytest
import toys  # noqa: F401  # pyright: ignore[reportUnusedImport]  # registers the test.* kinds

from larry.system.config import ConfigError, load, load_artifact, merge, resolve
from larry.system.graph import EventService, RequestService, StateService, StreamService
from larry.messages import Alarm, CommandVerdict, Distance, Mission, OperatorCommand

CONFIGS = Path(__file__).resolve().parent.parent / "configs"

BASE: dict[str, Any] = {
    "services": {
        "distance": {"stream": "larry::Distance"},
        "brake": {"stream": "larry::BrakeCommand"},
        "alarms": {"event": "larry::Alarm"},
        "mission": {"state": "larry::Mission"},
        "commands": {"request": "larry::OperatorCommand", "reply": "larry::CommandVerdict"},
    },
    "nodes": {
        "sensor": {"kind": "test.sensor", "params": {"period_ns": 50_000_000}, "wiring": {"distance": "distance"}},
        "brake": {"kind": "test.brake", "wiring": {"distance": "distance", "brake": "brake", "alarms": "alarms"}},
        "phases": {"kind": "test.phases", "wiring": {"mission": "mission"}},
        "client": {"kind": "test.client", "wiring": {"commands": "commands", "verdicts": "commands"}},
        "server": {"kind": "test.server", "wiring": {"commands": "commands", "verdicts": "commands"}},
    },
}


def test_services_of_every_kind() -> None:
    g = resolve(BASE).graph
    assert g.services["distance"] == StreamService(Distance)
    assert g.services["alarms"] == EventService(Alarm)
    assert g.services["mission"] == StateService(Mission)
    assert g.services["commands"] == RequestService(OperatorCommand, CommandVerdict)
    assert g.instance("sensor").make() == toys.Sensor(name="sensor", params=toys.SensorParams(period_ns=50_000_000))


@pytest.mark.parametrize(
    "override,match",
    [
        ({"services": {"x": {"stream": "larry::Nope"}}}, "unknown message"),
        ({"services": {"x": {"stream": "larry::Distance", "state": "larry::Distance"}}}, "give one of"),
        ({"services": {"x": {"request": "larry::OperatorCommand"}}}, "give one of"),
        ({"nodes": {"sensor": {"params": {"perod_ns": 1}}}}, "unknown params"),
        ({"nodes": {"sensor": {"params": {"period_ns": "fast"}}}}, "expected int"),
        ({"nodes": {"brake": {"kind": "test.nope"}}}, "unknown kind"),
        ({"run": {}}, "unknown keys"),
    ],
)
def test_errors_name_the_location(override: dict[str, Any], match: str) -> None:
    with pytest.raises(ConfigError, match=match):
        _ = resolve(merge(BASE, override))


def test_overlay_kind_change_replaces_params_and_wiring() -> None:
    merged = merge(BASE, {"nodes": {"sensor": {"kind": "test.raiser", "wiring": {"alarms": "alarms"}}}})
    assert merged["nodes"]["sensor"] == {"kind": "test.raiser", "wiring": {"alarms": "alarms"}}


def test_disabled_node_is_removed() -> None:
    g = resolve(merge(BASE, {"nodes": {"client": {"enabled": False}}})).graph
    assert "client" not in [i.name for i in g.instances]


def test_artifact_round_trip_and_tamper_check(tmp_path: Path) -> None:
    resolved = resolve(BASE, ("inline",))
    art = tmp_path / "art.json"
    _ = art.write_text(json.dumps(resolved.artifact()))
    assert load_artifact(art).hash == resolved.hash
    data = json.loads(art.read_text())
    data["config"]["nodes"]["sensor"]["params"]["period_ns"] = 1
    _ = art.write_text(json.dumps(data))
    with pytest.raises(ConfigError, match="hash mismatch"):
        _ = load_artifact(art)


@pytest.mark.parametrize("path", sorted(CONFIGS.glob("*.toml")), ids=lambda p: p.name)
def test_every_config_file_loads(path: Path) -> None:
    base = CONFIGS / "larry.toml"
    _ = load(base) if path == base else load(base, path)
