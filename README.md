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

# sim demo (configs/sim.toml): Larry cruises toward a wall, the brake fires, Larry stops short.
uv run python -m larry.run lockstep -O configs/sim.toml --show emergency_brake --show control_unit
# the same, free-running, one process per node over iceoryx2 (Ctrl+C or --seconds stops all):
uv run python -m larry.run launch -O configs/sim.toml --seconds 12 --show emergency_brake --show ultrasonic_sensor

# MAVLink demo (configs/sim_mavlink.toml, docs/bridges.md): control unit and operator behind MAVLink links.
# All in one process, deterministic, 30% seeded loss on the operator link:
uv run python -m larry.run lockstep -O configs/sim_mavlink.toml --ticks 120 --show operator_bridge --show cu_link
# Free-running: MU nodes (iceoryx2), fake vehicle as one process, links over UDP (127.0.0.1:14601-14604):
uv run python -m larry.run launch -O configs/sim_mavlink.toml --group ultrasonic_sensor,control_unit,cu_link --seconds 15 --show emergency_brake --show operator_bridge
# ...or with an interactive operator (second terminal):
uv run python -m larry.run launch -O configs/sim_mavlink.toml --group ultrasonic_sensor,control_unit,cu_link --exclude operator
uv run python -m fakes.operator_cli -O configs/sim_mavlink.toml       # then type: start_up, task 30 0, abort, ...

# deployment path: check once, run from the checked artifact
uv run python -m larry.config check configs/larry.toml -o build/larry.json
uv run python -m larry.run node emergency_brake --resolved build/larry.json

uv run pytest          # includes: every transport gives the same lockstep trace

# messages are defined in idl/larry.idl; after editing it:
uv run python -m larry.idl
# the MAVLink dialect is idl/larry_mavlink.xml; after editing it:
uv run python -m larry.mavlink.gen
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
| `larry.transports` | in-memory, iceoryx2, ZeroMQ; UDP links, routing, seeded loss |
| `idl/larry_mavlink.xml` → `larry.mavlink` | MAVLink dialect (generated), translation, ack/retry (pure); `docs/bridges.md` |
| `larry.clock` | injected time, fixed-rate schedule, shutdown |
| `fakes` (outside `larry`) | sim world, fake control unit (+ its MAVLink side), fake operator (node and CLI); loaded only when a config names `fakes.nodes` |

Design notes: `docs/`.
