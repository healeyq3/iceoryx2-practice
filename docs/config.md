# Configuration

## 1 What goes where

| TOML (`configs/`): changes between runs | Code: changes the program |
|---|---|
| node instances and their implementation (`kind`) | node implementations |
| node parameters | message types (`idl/larry.idl`) |
| services and wiring (explicit, port → service) | validation rules |
| trigger numbers (periods, timeouts: node params) | trigger kinds (`triggers()` in the node) |

`kind` is a key in the node registry (`larry.registry`), not an import path.
The registry is an allowlist. A config cannot run arbitrary code, and renaming a module does not break configs.
`node_packages = ["fakes.nodes"]` imports more kinds, from a second allowlist (`larry.config.NODE_PACKAGES`).

Services (`[services]`), one kind each:

```toml
ultrasonic = { stream = "larry::Distance", external = true }   # a driver writes it on the vehicle
mission    = { state = "larry::Mission" }
alarms     = { event = "larry::Alarm" }
commands   = { request = "larry::OperatorCommand", reply = "larry::CommandVerdict" }
```

`external = true` (streams and states): nothing in the graph writes the service; a driver or link adapter does. Without it, a read service with no writer is an error.

## 2 Files

- `configs/larry.toml`: the base: the mission unit alone, as on the vehicle.
- `configs/sim.toml`: overlay: the world outside the mission unit (fakes and link models).
- `configs/obstacle.toml`, `configs/battery_low.toml`: scenario overlays. Each starts with `[overlay] requires = ["sim.toml"]`; the loader applies the required files first, once each.

Overlay rules:
- Tables merge. Other values replace.
- An overlay that sets a node's `kind` replaces that node's `params` and `wiring`. (The params of one implementation mean nothing to another.)
- `enabled = false` removes a node. The result is checked like any graph.

## 3 Pipeline

```
check (CI, deploy)                               run (on the unit)
base + overlays ─► merge ─► validate ─► artifact ─► verify hashes ─► Graph ─► run
                                        (JSON)      (µs)             (35 µs, re-validates)
```

```sh
uv run python -m larry.config check configs/larry.toml -O configs/sim.toml -o build/larry.json
uv run python -m larry.launch sim configs/larry.toml -O configs/sim.toml --until 60   # writes its own artifact
```

The artifact holds the merged config, its hash, and the schema hash of every message type it uses.
At startup the runtime refuses an artifact if:
- the config hash does not match (edited or corrupted), or
- a schema hash differs from the message code (checked against other messages).

The runtime still builds and validates the graph. This costs about 35 µs, once, and never per step. It is a cheap safety net: do not trust an artifact blindly.

Validation errors name the exact location, for example:
`nodes.emergency_brake.params: unknown params ['treshold_m']; EmergencyBrake takes ['threshold_m']`.

## 4 Trade-off

Config as data moves wiring checks from compile time (as a Rust graph in code would have) to startup.
To compensate:
- startup checks are strict (unknown keys, types, wiring, writers), and
- a test loads every combination of the files in `configs/` (`tests/test_config.py`), so a broken config fails CI.
