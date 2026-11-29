# Configuration

## 1 What goes where

| TOML (`configs/`): changes between runs | Code: changes the program |
|---|---|
| node instances and their implementation (`kind`) | node implementations |
| node parameters | message types (`idl/larry.idl`) |
| services and wiring (explicit, port → service) | validation rules |
| transport, tick period | |

`kind` is a key in the node registry (`larry.registry`), not an import path.
The registry is an allowlist. A config cannot run arbitrary code, and renaming a module does not break configs.

## 2 Files

- `configs/larry.toml`: the base. It is complete.
- `configs/*.toml`: overlays. Each states only how it differs from the base.

Overlay rules:
- Tables merge. Other values replace.
- An overlay that sets a node's `kind` replaces that node's `params` and `wiring`. (The params of one implementation mean nothing to another.)
- `enabled = false` removes a node. The result is checked like any graph.
- An overlay can build on other overlays: `[overlay] requires = ["sim.toml"]` (paths relative to the overlay's directory).
  `load` applies the required files first, and each file only once. So `-O sim_mavlink.toml` alone gives the sim with MAVLink, and `sim_mavlink.toml` states only how it differs from `sim.toml`.
  A cycle is an error. `[overlay]` is not part of the merged config.

## 3 Pipeline

```
check (CI, deploy)                               run (on the unit)
base + overlays ─► merge ─► validate ─► artifact ─► verify hashes ─► Graph ─► run
                                        (JSON)      (µs)             (35 µs, re-validates)
```

```sh
uv run python -m larry.config check configs/larry.toml -O configs/zmq.toml -o build/larry.json
uv run python -m larry.run node emergency_brake --resolved build/larry.json
```

The artifact holds the merged config, its hash, and the schema hash of every message type it uses.
At startup the runtime refuses an artifact if:
- the config hash does not match (edited or corrupted), or
- a schema hash differs from the message code (checked against other messages).

The runtime still builds and validates the graph. This costs about 35 µs, once, and never per tick. It is a cheap safety net: do not trust an artifact blindly.

Validation errors name the exact location, for example:
`nodes.emergency_brake.params: unknown params ['treshold_m']; EmergencyBrake takes ['threshold_m']`.

## 4 Trade-off

Config as data moves wiring checks from compile time (as a Rust graph in code would have) to startup.
To compensate:
- startup checks are strict (unknown keys, types, wiring, writers), and
- a test loads every combination of the files in `configs/`, in two orders, and requires the same result (`tests/test_config.py`). So a broken config fails CI, and shipped overlays commute: no file name has to sort before another.

## 5 Node packages (fakes)

The sim nodes (`fake.sim.world`, `fake.control_unit`) live in `src/fakes/`, outside `larry` (`about-larry.md` §7). A config that uses them names their package:

```toml
[run]
node_packages = ["fakes.nodes"]
```

- `larry.nodes` is always loaded. Every other package must be in `larry.config.NODE_PACKAGES`, an allowlist in code. So a config still cannot import arbitrary modules.
- A node's `kind` must come from a package that *this config* loads. A process that has imported `fakes` for some other reason still refuses `fake.*` kinds in a config that does not name `fakes.nodes`.
- `larry` names `fakes.nodes` only as a string, and imports it only when a config asks. `tests/test_sim.py` checks that loading the base config leaves `fakes` unimported.
- Kinds start with `fake.` exactly when they are defined in `fakes` (`larry.registry`). So `grep fake. configs/x.toml` finds every fake in a config.

Packaging: `uv_build` accepts several top-level modules, so `pyproject.toml` has `module-name = ["larry", "fakes"]`. Both are installed. The separation is by package and import discipline, not by distribution. A deployment build that must not contain fakes would be a second distribution; there is no need for one yet.

## 6 Links

A service that leaves the computer is a *link* (`bridges.md`): a stream of `larry::MavlinkFrame`, plus an entry in `[links]`:

```toml
[links]
op_uplink = { udp = "127.0.0.1:14603", loss = 0.3, seed = 1 }
```

- Free-running, the writer sends each frame as one UDP datagram to `udp`, and the reader binds it. In lockstep, a link stays on the in-process transport.
- `loss` drops the writer's frames with a generator seeded by (`seed`, service). So a lockstep run with a lossy link is reproducible.
- Checked: the service exists and carries `MavlinkFrame`; the address parses; the loss is a probability; no two links share an address.
