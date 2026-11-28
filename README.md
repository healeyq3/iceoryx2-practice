## About

A learning repo: the nervous system of a toy autonomous car ("Larry"), built on [iceoryx2](https://ekxide.github.io/iceoryx2-book/main/getting-started/robot-nervous-system/index.html).
It started from the iceoryx2 book's "A Robot Nervous System" tutorial (that code is in git history at `4d07163`).
The system it is designed against: `docs/about-larry.md`. Plan: `docs/roadmap.md`.

## Running

The same node code runs in every mode; only the runner, clock, and transport change.

What runs, with which parameters and wiring, is configured in `configs/larry.toml` (overlays: `configs/*.toml`; see `docs/config.md`).

```sh
# one process per node, real time (two terminals). Overlay example: -O configs/zmq.toml
uv run python -m larry.run node emergency_brake
uv run python -m larry.run node ultrasonic_sensor

# all nodes in one process, lockstep, simulated time (runs instantly):
uv run python -m larry.run lockstep --transport memory     # or: iceoryx2, zmq

# deployment path: check once, run from the checked artifact
uv run python -m larry.config check configs/larry.toml -o build/larry.json
uv run python -m larry.run node emergency_brake --resolved build/larry.json

uv run pytest          # includes: every transport gives the same lockstep trace

# messages are defined in idl/larry.idl; after editing it:
uv run python -m larry.idl
```

## Layout

| Module | Role |
|---|---|
| `idl/larry.idl` → `larry.messages` | message definitions (generated; `larry.idl` is the generator) |
| `larry.node` | the node contract: a step function |
| `larry.nodes` | the nodes |
| `larry.ports` | what nodes need from messaging (stream, event) |
| `configs/*.toml` → `larry.config` | which nodes run, parameters, wiring; check → artifact → run |
| `larry.registry` | node kinds that config may name |
| `larry.graph` | the checked graph: ports → services |
| `larry.runtime` | runners: free-running and lockstep |
| `larry.transports` | in-memory, iceoryx2, ZeroMQ |
| `larry.clock` | injected time, fixed-rate schedule, shutdown |

Design notes: `docs/`.
