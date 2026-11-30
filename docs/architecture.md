# Architecture

Start here. This page tells you what the system is, in which order to read the code, and why each decision was made.
The math is in `lockstep.md` §5–7. The requirements are in `about-larry.md`.

## 1 The model in five sentences

1. A **node** is a deterministic step: `outputs = node.step(inputs, activation)`. It keeps its own state, and it never touches a clock, a transport, or a service name.
2. **Ports** are what a node exchanges (data flow). There are four kinds: Stream, State, Event, Request.
3. **Triggers** are what makes a node step (control flow): `Every`, `OnWrite`, `Deadline`, and a wake-up the node asks for (`AbstractWakingNode.wake_at_ns()`). The node that steps declares them.
4. **Time is t only.** A write stamped t triggers its readers at the same t. In code every time is an `int` of nanoseconds named `..._ns` (`act.t_ns`, `period_ns`, `clock.now_ns()`); config params in seconds are `float`, named `..._s`. Inside an instant, the conductor orders the steps in *waves*; nodes never see the waves.
5. **One node per process.** The launcher creates every iceoryx2 service first, then starts one process per node. In real time each node runs its own loop. In sim the launcher is the *conductor*: it owns time, and data still goes over iceoryx2.

## 2 Ports (`larry.core.ports`)

| Kind | Input field type | Output field type | Writers | Semantics |
|---|---|---|---|---|
| Stream | `tuple[M, ...]` | `tuple[M, ...]` | one | every message since the last step, in order (at most `depth`) |
| State | `Latest[M]` (value, t_ns, changed) | `M \| None` (None: no write) | one | the latest value; a late reader sees it at once |
| Event | `frozenset[E]` | `frozenset[E]` | many | the ids written since the last step; repeats collapse, no payload |
| Request | server: `tuple[Incoming[Q], ...]` → `tuple[Reply[R], ...]`; client: `tuple[Outgoing[Q], ...]` → `tuple[Response[R], ...]` | | many clients, one server | the server answers each request in the step that receives it; the reply goes to that client only |

A port is an `Annotated` field: `distance: Annotated[tuple[Distance, ...], StreamIn(Distance, depth=4)]`.
The field shape is checked when the node class is defined.

**Why four kinds.** The first pass (tag `first-pass`) had only Stream and Event. Values that hold until they change (mission phase, vehicle state) became streams republished every tick, and verdicts became a stream keyed by command ID (`lessons-learned.md` §1). State and Request remove those hacks. Event stays for happenings with no data and many writers (Larry's `alarms`: the brake and the battery monitor both raise them).

## 3 Triggers (`larry.core.triggers`)

```python
def triggers(self) -> Triggers:                       # kinds in code ...
    return (OnWrite("distance"), Deadline("distance", ns_from_s(self.params.timeout_s)))   # ... numbers from params
```

| Trigger | Fires at | Cause in `act.causes` |
|---|---|---|
| (always) | t0_ns, once | `Start` (`act.started`) |
| `Every(period_ns, name, offset_ns)` | t0_ns + offset_ns + k·period_ns | `Tick(name)` (`act.ticked(name)`) |
| `OnWrite(port)` | each write to that input | `Wrote(port)` |
| `Deadline(port, timeout_ns)` | no write for `timeout_ns` (from t0_ns, then from each write); fires once | `Missed(port)` |
| `wake_at_ns()` (an `AbstractWakingNode`) | the time the node asked for after its last step (kept in its state; the runner reads it once per step) | `Woke` |

The **receiver** declares every trigger. A writer only writes; it never knows who reacts.

`Schedule` is the trigger state of one node. It never reads a clock: the conductor or the real-time loop passes the time in.
The real-time loop and the sim conductor use the same `Schedule`, so "due" means the same in both.

## 4 Who owns time: the conductor and the real-time loop

```
                     ┌───────────── larry.runtime.launch ─────────────┐
config ─► artifact ─►│ IoxServices: create every service      │
                     │ start one larry.runtime.proc per node          │
                     └──────┬───────────────────────┬─────────┘
                    real    │                       │   sim
          larry.runtime.realtime    ▼                       ▼   larry.runtime.sim.Conductor + larry.runtime.remote.RemoteRunner
   (per process)  waiter.wait(next time) ─►    step phase ─► barrier ─► commit phase ─► barrier
                  schedule.take(now)           (pipes: times, causes, port names only)
                  runner.step(act); runner.commit()
                              │                       │
                              └──── larry.runtime.runner.NodeRunner (one node, one transport) ─── iceoryx2 ────┘
```

| Mode | Command | Time | Deterministic |
|---|---|---|---|
| real time | `uv run larry real configs/larry.toml -O configs/sim.toml --duration 20 --show mission` | each node's monotonic clock | no (recorded, so replay is exact) |
| sim | `uv run larry sim configs/larry.toml -O configs/sim.toml --until 90 --show mission` | the conductor's logical time | yes |
| in-process sim (test harness) | add `--local` | logical | yes, and equal to sim |
| replay | `uv run larry replay DIR [--set NODE.PARAM=VALUE]` | the record's | yes |

Add `--record DIR` to any run, then replay `DIR`.

**One instant in sim** (`Conductor.instant`):
1. Wave 1: every node with a timer due at t.
2. Every node of the wave reads and steps (outputs held), then every node of the wave writes.
3. The writes mark their readers' `OnWrite` triggers at t: those nodes form the next wave.
4. Repeat until a wave triggers nothing; more than 64 waves is a zero-delay loop (an error naming the nodes).

**In real time** (`run_realtime`): sleep in the WaitSet until a watched input is notified, the next trigger time, or shutdown. A notified input is "written at now" (the receive time). Take the due activation, step, commit.

## 5 Layout and reading order

`src/larry/` has one directory per layer. A layer imports only from the layers above it in this table (and from `messages.py`).

| Directory | Layer | Read |
|---|---|---|
| `core/` | the node contract: what a node author imports | `ports.py` (the four kinds), `triggers.py` (triggers, causes, `Schedule.take`), `node.py` (the contract); also `clock.py`, `message.py`, `registry.py`, `abstract.py` (the abstract/final pattern) |
| `idl/`, `messages.py` | messages: the IDL generator and its generated output | `messages.py` is what nodes import |
| `system/` | what runs and how it is wired | `graph.py` (checks; `fanout`: who a write reaches), `config.py` (TOML → checked graph → artifact) |
| `runtime/` | executing nodes | `runner.py` (step / commit; the contracts types cannot express), `sim.py` (the conductor: instants, waves), `realtime.py` (the same Schedule on a clock), `transport.py` + `transports/memory.py`, `transports/iox.py` (envelopes, services, the waiter), `launch.py`, `proc.py`, `remote.py` (processes, the control channel), `shutdown.py` (SIGINT/SIGTERM as a flag and a wakeup), `latency.py` (prompt timer wakeups on macOS), `udp.py` (the UDP link adapter: a process outside the graph) |
| `record/` | R-N-05 | `recording.py`, `replay.py` |
| `mavlink/` | the bridges' wire format | `codec.py`, `translate.py`, `reliable.py` (commands with ack and retry) |
| `nodes/` | Larry's nodes; one directory per kind prefix | start with `safety/emergency_brake.py` (a whole node in 70 lines), then `mission/state_machine.py` and `bridges/` |
| `cli.py` | the `larry` command | |

Suggested order for a first read: `nodes/safety/emergency_brake.py` → `core/ports.py` → `core/triggers.py` → `core/node.py` → `runtime/runner.py` → `runtime/sim.py` → `runtime/realtime.py` → `system/graph.py` → the transports → `runtime/launch.py`.

## 6 Larry's graph

Mission unit (`configs/larry.toml`). `external`: a driver or a link writes it on the vehicle; in sim the fakes do.

| Node | Triggers | Reads | Writes |
|---|---|---|---|
| `emergency_brake` | OnWrite + Deadline ultrasonic | ultrasonic (Stream) | brake (Stream), alarms (Event) |
| `obstacle_fusion` | OnWrite + Deadline ultrasonic, lidar | ultrasonic, lidar (Stream) | obstacle (State) |
| `battery_monitor` | OnWrite battery | battery (State) | alarms (Event) |
| `mission` | OnWrite on all six inputs | commands (Request server), vehicle_state, cu_status, cu_link, operator_link (State), alarms (Event) | mission, maneuver (State, on change), verdicts (replies) |
| `planner` | OnWrite mission | mission, vehicle_state | path (State) |
| `trajectory` | Every 0.1 s | mission, path, vehicle_state, obstacle | guidance (Stream) |
| `cu_bridge` | OnWrite guidance, brake, maneuver, downlink; Deadline downlink; Every heartbeat; wake-up (retries) | those | uplink frames, vehicle_state, cu_status, cu_link |
| `operator_bridge` | OnWrite uplink, verdicts; Deadline uplink; Every heartbeat, telemetry | uplink frames, verdicts (Request client), mission, vehicle_state, obstacle | downlink frames, commands, operator_link |

Sim (`configs/sim.toml`, package `fakes`): `sim_world` (dynamics, a wall, sensor-pipeline outputs), `control_unit` (computer 2, with its MAVLink side), `operator` (computer 3, scripted), and four `fake.link` nodes (latency, jitter, seeded loss) in place of UDP. Overlays `obstacle.toml` and `battery_low.toml` declare `[overlay] requires = ["sim.toml"]`.

## 7 Decisions and their reasons

| Decision | Reason | Where it is enforced |
|---|---|---|
| Zero delay; waves order an instant | Nothing physical adds delay inside the MU; a δ would be an arbitrary model parameter. Real delays (links) are nodes that model them. | `runtime/sim.py`, `tests/test_sim.py` |
| The receiver declares triggers | Writers do not know their readers (iceoryx2: a notifier does not know its listeners). Two readers of one port can react differently. | `core/node.py` checks trigger ports |
| Kinds in code, numbers in params | A config cannot invent a trigger; it can tune one. | `triggers()` reads params |
| One node per process | Matches deployment; no in-process scheduler to keep consistent with the real one. The in-process sim is a test harness only, and a test keeps it equal to the multi-process sim. | `tests/test_scenarios.py::test_across_processes_equals_in_process` |
| Our own timers, not iceoryx2's | `attach_interval`/`attach_deadline` read iceoryx2's clock; no clock can be injected. The WaitSet only waits for fds with a timeout. | `runtime/transports/iox.py` (`IoxWaiter`) |
| Services created by the launcher, sized from the graph | Blackboards need their creator first; defaults are small (2-sample buffers). | `IoxServices` |
| Step, then commit (two barriers per wave) | A State keeps only its latest value: without the step barrier, a reader could see a write of its own wave. | `runtime/runner.py`, `runtime/sim.py` |
| The conductor sees no data | "The external runner owns time only." Commits report port names, replied clients, and the wake-up request. | `runtime/runner.py` (`Commit`), `runtime/remote.py` |
| Each node records its own steps | One node per process: no recorder process; replay is a fresh node stepped on the record. | `record/recording.py`, `tests/test_replay.py` |
| A node keeps its own state; the graph holds only its recipe | Reads as plain code (`self.phase = ...`), with no state threaded through `step`. Determinism needs only that outputs depend on the params and the (inputs, act) since construction. Each runner and each replay makes its own node (`Instance.make()`), so no two runs share state. A node's only init fields are `name` and `params` (a frozen `Params` dataclass: `step` cannot change a param, and the type checker rejects it too); every other field is state, `init=False`. `AbstractNode` checks both rules. | `core/node.py`, `system/graph.py`, `tests/test_sim.py::test_two_runs_of_one_graph_share_no_node_state` |
| Strict typing, 0 errors and 0 warnings | Asked for; generated messages declare their field types. | `tests/test_types.py` |

## 8 Open items

- **Timer lag in real time** (roadmap 13, bounded). macOS timer coalescing made timer-driven nodes step up to about 5 ms late. Each real-time node thread now asks for latency tier 0 (`runtime/latency.py`): at most about 1.1 ms late. Data-triggered nodes: under 0.1 ms. To go lower: the Mach real-time policy (about 0.07 ms), which needs a CPU budget per node.
- **No interactive operator CLI yet** (roadmap 15). The UDP link adapter exists (`runtime/udp.py`, `[links.X]`); the operator side is still the scripted fake.
- **Sensor readers and processors** (raw data → Distance) are not written: in sim the world replaces them (about-larry.md §7).
- **Clearing a fault** (CLEAR_FAULT) is not modelled: brake and controlled stop latch.
- **Removed from main:** the ZeroMQ transport and the tick runtime.
- **Liveness as an Event** (design note D1): iceoryx2's dead-node event as an Event input of the brake. Not written.
- **Cross-computer sim**: the conductor's pipes would become a network channel; the protocol (times, causes, port names) does not change.

Each item is a roadmap step (`roadmap.md` steps 13–19).

## 9 Checks

```sh
uv run pytest -q          # about 20 s (includes 15-process sim and real-time runs)
uv run basedpyright       # 0 errors, 0 warnings (also a test)
```
