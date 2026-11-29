## About

A learning repo: the nervous system of a toy autonomous car ("Larry"), built on [iceoryx2](https://ekxide.github.io/iceoryx2-book/main/getting-started/robot-nervous-system/index.html).
It started from the iceoryx2 book's "A Robot Nervous System" tutorial (that code is in git history at `4d07163`).
The system it is designed against: `docs/about-larry.md`. Plan: `docs/roadmap.md`. Decisions that are still open: `docs/open-questions.md`.

## Running

The same node code runs in every mode; only the runner, clock, and transport change.

What runs, with which parameters and wiring, is configured in `configs/larry.toml` (overlays: `configs/*.toml`; see `docs/config.md`).

```sh
# one process per node, real time (two terminals). Overlay example: -O configs/zmq.toml
uv run python -m larry.run node emergency_brake
uv run python -m larry.run node ultrasonic_sensor

# all nodes in one process, lockstep, simulated time (runs instantly):
uv run python -m larry.run lockstep --transport memory     # or: iceoryx2, zmq

# mission demos (docs/mission.md). --show NODE or NODE.PORT selects what to print.
# Obstacle case (configs/sim.toml): start up, leave base, drive to the task; a wall is in the way,
# the brake fires, CONTROLLED_STOP:
uv run python -m larry.run lockstep -O configs/sim.toml --ticks 250 --show mission.transitions --show mission.verdicts --show emergency_brake
# Battery-low case (configs/battery_low.toml): the battery runs low on the way, Larry returns to base:
uv run python -m larry.run lockstep -O configs/battery_low.toml --ticks 300 --show mission.transitions
# the obstacle case, free-running, one process per node over iceoryx2 (Ctrl+C or --seconds stops all):
uv run python -m larry.run launch -O configs/sim.toml --seconds 25 --show mission.transitions --show emergency_brake

# MAVLink (configs/sim_mavlink.toml, docs/bridges.md): control unit and operator behind MAVLink links.
# All in one process, deterministic, 30% seeded loss on the operator link (add -O configs/battery_low.toml for case 2):
uv run python -m larry.run lockstep -O configs/sim_mavlink.toml --ticks 250 --show mission.transitions --show mission.verdicts --show cu_link.brake
# Free-running: MU nodes (iceoryx2), fake vehicle as one process, links over UDP (127.0.0.1:14601-14604):
uv run python -m larry.run launch -O configs/sim_mavlink.toml --group ultrasonic_sensor,control_unit,cu_link --seconds 25 --show mission.transitions --show emergency_brake
# ...or with an interactive operator (second terminal):
uv run python -m larry.run launch -O configs/sim_mavlink.toml --group ultrasonic_sensor,control_unit,cu_link --exclude operator
uv run python -m fakes.operator_cli -O configs/sim_mavlink.toml       # then type: start_up, task 40 0, leave_base, ...

# lockstep across processes (docs/lockstep.md §6): an external runner owns time and grants ticks;
# each process runs some nodes. iceoryx2 inside the mission unit, MAVLink/UDP on the links, end-of-tick
# markers on both. The trace digest printed at the end equals the one of `lockstep` for the same config:
uv run python -m larry.run lockstep -O configs/sim.toml --ticks 250 --show none                 # trace f5291b98803d7b93
uv run python -m larry.run cosim -O configs/sim.toml --ticks 250 --group ultrasonic_sensor,control_unit --show mission.transitions
uv run python -m larry.run cosim -O configs/battery_low.toml --ticks 300 --group ultrasonic_sensor,control_unit --show none   # trace 1f68626ebc402307
# three "computers": vehicle (sim world + fake CU + its MAVLink side), operator, and the MU nodes, one process each:
uv run python -m larry.run cosim -O configs/sim_mavlink.toml --ticks 250 --group ultrasonic_sensor,control_unit,cu_link --show mission.transitions   # trace 99d3516767513aa9
# a process started by hand: run the command that the runner prints, in a second terminal.
# --timeout: seconds a tick may take; a process that dies or hangs stops the run with its name
uv run python -m larry.run cosim -O configs/sim.toml --ticks 250 --external operator --timeout 5

# recording and replay (docs/recording.md): --record DIR in every mode (node, group, lockstep, launch, cosim)
# writes one MCAP file per process. Free-running, the MU logic as one process, over iceoryx2:
uv run python -m larry.run launch -O configs/sim.toml --seconds 25 --show none --group mission,planner,obstacle_fusion,emergency_brake --record build/rec
uv run python -m larry.recording info build/rec       # check it (schemas, config) and summarize
uv run python -m larry.run replay build/rec           # every node from its own recorded inputs: "bit-for-bit equal"
uv run python -m larry.run replay build/rec --live mission,planner,obstacle_fusion,emergency_brake   # the MU logic live, the rest recorded
# what-if: the same inputs, another brake threshold; prints the first divergence per node (brake, then mission, then planner)
uv run python -m larry.run replay build/rec --live mission,planner,obstacle_fusion,emergency_brake --set nodes.emergency_brake.params.threshold_m=4.0
# a lockstep or cosim recording replays the same way (and a cosim recording equals the lockstep one):
uv run python -m larry.run cosim -O configs/sim_mavlink.toml --ticks 250 --group ultrasonic_sensor,control_unit,cu_link --show none --record build/rec-cosim

# deployment path: check once, run from the checked artifact
uv run python -m larry.config check configs/larry.toml -o build/larry.json
uv run python -m larry.run node emergency_brake --resolved build/larry.json

uv run pytest          # includes: every transport, and the cross-process run, give the same lockstep trace; record → replay is bit for bit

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
| `larry.nodes` | the nodes: sensor, brake, mission state machine, planner, obstacle fusion, bridges (`docs/mission.md`) |
| `larry.ports` | what nodes need from messaging (stream, event) |
| `configs/*.toml` → `larry.config` | which nodes run, parameters, wiring; overlays that `require` others; check → artifact → run |
| `larry.registry` | node kinds that config may name |
| `larry.graph` | the checked graph: ports → services |
| `larry.runtime` | runners: free-running and lockstep; tick sources |
| `larry.cosim` | lockstep across processes: the external runner and its control channel (ZMQ) |
| `larry.trace` | tick records as exact JSON lines: digest, merge |
| `larry.recording` | tick records to MCAP, one file per process (any mode); checked reading (`docs/recording.md`) |
| `larry.replay` | replay a node or a live subgraph from a recording, bit for bit; what-if divergences |
| `larry.transports` | in-memory, iceoryx2, ZeroMQ; UDP links, routing, seeded loss; end-of-tick markers for lockstep across processes |
| `idl/larry_mavlink.xml` → `larry.mavlink` | MAVLink dialect (generated), translation, ack/retry (pure); `docs/bridges.md` |
| `larry.clock` | injected time, fixed-rate schedule, shutdown |
| `fakes` (outside `larry`) | sim world (wall, lidar, battery), fake control unit with maneuvers (+ its MAVLink side), fake operators (MAVLink, bus, CLI); loaded only when a config names `fakes.nodes` |

Design notes: `docs/`.
