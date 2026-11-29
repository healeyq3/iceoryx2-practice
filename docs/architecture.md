# Architecture

Start here. This page tells you what the system is, in which order to read the code, and why each decision was made.
The math is in `lockstep.md` §5–7. The requirements are in `about-larry.md`.

## 1 The model in five sentences

1. A **node** is a pure step function: `(state', outputs) = step(state, inputs, activation)`. It never touches a clock, a transport, or a service name.
2. **Ports** are what a node exchanges (data flow). There are four kinds: Stream, State, Event, Request.
3. **Triggers** are what makes a node step (control flow): `Every`, `OnWrite`, `Deadline`, and the `WakeAt` output. The node that steps declares them.
4. **Time is t only.** A write stamped t triggers its readers at the same t. Inside an instant, the conductor orders the steps in *waves*; nodes never see the waves.
5. **One node per process.** The launcher creates every iceoryx2 service first, then starts one process per node. In real time each node runs its own loop. In sim the launcher is the *conductor*: it owns time, and data still goes over iceoryx2.

## 2 Ports (`larry.ports`)

| Kind | Input field type | Output field type | Writers | Semantics |
|---|---|---|---|---|
| Stream | `tuple[T, ...]` | `tuple[T, ...]` | one | every message since the last step, in order (at most `depth`) |
| State | `Latest[T]` (value, t, changed) | `T \| None` (None: no write) | one | the latest value; a late reader sees it at once |
| Event | `frozenset[E]` | `frozenset[E]` | many | the ids written since the last step; repeats collapse, no payload |
| Request | server: `tuple[Incoming[Q], ...]` → `tuple[Reply[R], ...]`; client: `tuple[Outgoing[Q], ...]` → `tuple[Response[R], ...]` | | many clients, one server | the server answers each request in the step that receives it; the reply goes to that client only |

A port is an `Annotated` field: `distance: Annotated[tuple[Distance, ...], StreamIn(Distance, depth=4)]`.
The field shape is checked when the node class is defined.

**Why four kinds.** The branch `step-4-outside-world` had only Stream and Event. Values that hold until they change (mission phase, vehicle state) became streams republished every tick, and verdicts became a stream keyed by command ID (`lessons-learned.md` §1). State and Request remove those hacks. Event stays for happenings with no data and many writers (Larry's `alarms`: the brake and the battery monitor both raise them).

## 3 Triggers (`larry.triggers`)

```python
def triggers(self) -> Triggers:                       # kinds in code ...
    return (OnWrite("distance"), Deadline("distance", seconds(self.timeout_s)))   # ... numbers from params
```

| Trigger | Fires at | Cause in `act.causes` |
|---|---|---|
| (always) | t0, once | `Start` (`act.started`) |
| `Every(period, name, offset)` | t0 + offset + k·period | `Tick(name)` (`act.ticked(name)`) |
| `OnWrite(port)` | each write to that input | `Wrote(port)` |
| `Deadline(port, timeout)` | no write for `timeout` (from t0, then from each write); fires once | `Missed(port)` |
| `WakeAt` output field | the time the node asked for in its last step | `Woke` |

The **receiver** declares every trigger. A writer only writes; it never knows who reacts.

`Schedule` is the trigger state of one node. It never reads a clock: the conductor or the real-time loop passes the time in.
The real-time loop and the sim conductor use the same `Schedule`, so "due" means the same in both.

## 4 Who owns time: the conductor and the real-time loop

```
                     ┌───────────── larry.launch ─────────────┐
config ─► artifact ─►│ IoxServices: create every service      │
                     │ start one larry.proc per node          │
                     └──────┬───────────────────────┬─────────┘
                    real    │                       │   sim
          larry.realtime    ▼                       ▼   larry.sim.Conductor + larry.remote.RemoteRunner
   (per process)  waiter.wait(next time) ─►    step phase ─► barrier ─► commit phase ─► barrier
                  schedule.take(now)           (pipes: times, causes, port names only)
                  runner.step(act); runner.commit()
                              │                       │
                              └──── larry.runner.NodeRunner (one node, one transport) ─── iceoryx2 ────┘
```

| Mode | Command | Time | Deterministic |
|---|---|---|---|
| real time | `uv run python -m larry.launch real configs/larry.toml -O configs/sim.toml --duration 20 --show mission` | each node's monotonic clock | no (recorded, so replay is exact) |
| sim | `uv run python -m larry.launch sim configs/larry.toml -O configs/sim.toml --until 90 --show mission` | the conductor's logical time | yes |
| in-process sim (test harness) | add `--local` | logical | yes, and equal to sim |
| replay | `uv run python -m larry.replay DIR [--set NODE.PARAM=VALUE]` | the record's | yes |

Add `--record DIR` to any run, then replay `DIR`.

**One instant in sim** (`Conductor.instant`):
1. Wave 1: every node with a timer due at t.
2. Every node of the wave reads and steps (outputs held), then every node of the wave writes.
3. The writes mark their readers' `OnWrite` triggers at t: those nodes form the next wave.
4. Repeat until a wave triggers nothing; more than 64 waves is a zero-delay loop (an error naming the nodes).

**In real time** (`run_realtime`): sleep in the WaitSet until a watched input is notified, the next trigger time, or shutdown. A notified input is "written at now" (the receive time). Take the due activation, step, commit.

## 5 Reading order

| # | File | Lines | What to look for |
|---|---|---|---|
| 1 | `src/larry/nodes/emergency_brake.py` | 70 | a whole node: ports, triggers, step |
| 2 | `src/larry/ports.py` | 280 | the four kinds and their value types |
| 3 | `src/larry/triggers.py` | 260 | triggers, causes, `Schedule.take` |
| 4 | `src/larry/node.py` | 95 | the node contract |
| 5 | `src/larry/runner.py` | 250 | step / commit; the contracts types cannot express |
| 6 | `src/larry/sim.py` | 200 | the conductor: instants and waves |
| 7 | `src/larry/realtime.py` | 65 | the same Schedule on a clock |
| 8 | `src/larry/graph.py` | 260 | wiring checks; `fanout` (who a write reaches) |
| 9 | `src/larry/transport.py`, `transports/memory.py` | 400 | the transport interface and its reference implementation |
| 10 | `src/larry/transports/iox.py` | 480 | the same on iceoryx2 (envelopes, services, the waiter) |
| 11 | `src/larry/launch.py`, `proc.py`, `remote.py` | 490 | processes and the control channel |
| 12 | `src/larry/recording.py`, `replay.py` | 270 | R-N-05 |
| 13 | `src/larry/nodes/mission.py`, the bridges | 560 | the mission logic |

Supporting: `clock.py` (time, shutdown), `config.py` (TOML → checked graph → artifact), `idl.py` (messages), `mavlink/` (dialect, codec, reliable commands), `abstract.py` (the abstract/final pattern).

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
| `cu_bridge` | OnWrite guidance, brake, maneuver, downlink; Deadline downlink; Every heartbeat; WakeAt (retries) | those | uplink frames, vehicle_state, cu_status, cu_link |
| `operator_bridge` | OnWrite uplink, verdicts; Deadline uplink; Every heartbeat, telemetry | uplink frames, verdicts (Request client), mission, vehicle_state, obstacle | downlink frames, commands, operator_link |

Sim (`configs/sim.toml`, package `fakes`): `sim_world` (dynamics, a wall, sensor-pipeline outputs), `control_unit` (computer 2, with its MAVLink side), `operator` (computer 3, scripted), and four `fake.link` nodes (latency, jitter, seeded loss) in place of UDP. Overlays `obstacle.toml` and `battery_low.toml` declare `[overlay] requires = ["sim.toml"]`.

## 7 Decisions and their reasons

| Decision | Reason | Where it is enforced |
|---|---|---|
| Zero delay; waves order an instant | Nothing physical adds delay inside the MU; a δ would be an arbitrary model parameter. Real delays (links) are nodes that model them. | `sim.py`, `tests/test_sim.py` |
| The receiver declares triggers | Writers do not know their readers (iceoryx2: a notifier does not know its listeners). Two readers of one port can react differently. | `node.py` checks trigger ports |
| Kinds in code, numbers in params | A config cannot invent a trigger; it can tune one. | `triggers()` reads params |
| One node per process | Matches deployment; no in-process scheduler to keep consistent with the real one. The in-process sim is a test harness only, and a test keeps it equal to the multi-process sim. | `tests/test_scenarios.py::test_across_processes_equals_in_process` |
| Our own timers, not iceoryx2's | `attach_interval`/`attach_deadline` read iceoryx2's clock; no clock can be injected. The WaitSet only waits for fds with a timeout. | `transports/iox.py` (`IoxWaiter`) |
| Services created by the launcher, sized from the graph | Blackboards need their creator first; defaults are small (2-sample buffers). | `IoxServices` |
| Step, then commit (two barriers per wave) | A State keeps only its latest value: without the step barrier, a reader could see a write of its own wave. | `runner.py`, `sim.py` |
| The conductor sees no data | "The external runner owns time only." Commits report port names, replied clients, and WakeAt. | `runner.Commit`, `remote.py` |
| Each node records its own steps | One node per process: no recorder process; replay is the step function on the record. | `recording.py`, `tests/test_replay.py` |
| Strict typing, 0 errors and 0 warnings | Asked for; generated messages declare their field types. | `tests/test_types.py` |

## 8 Open items

- **Timer lag in real time.** Periodic nodes show up to about 5 ms lag on macOS (data-triggered nodes: under 0.1 ms). Likely the WaitSet timeout granularity. Not investigated.
- **No UDP adapter and no interactive operator CLI yet.** The bridges' frame streams are ready for one; on the vehicle it would write the `external` link services.
- **Sensor readers and processors** (raw data → Distance) are not written: in sim the world replaces them (about-larry.md §7).
- **Clearing a fault** (CLEAR_FAULT, E-16) is not modelled: brake and controlled stop latch.
- **Removed from main:** the ZeroMQ transport and the tick runtime.
- **Liveness as an Event** (design note D1): iceoryx2's dead-node event as an Event input of the brake. Not written.
- **Cross-computer sim** (OQ-21): the conductor's pipes would become a network channel; the protocol (times, causes, port names) does not change.

Each item is a roadmap step (`roadmap.md` E5–E11).

## 9 Checks

```sh
uv run pytest -q          # 174 tests, about 20 s (includes 15-process sim and real-time runs)
uv run basedpyright       # 0 errors, 0 warnings (also a test)
```
