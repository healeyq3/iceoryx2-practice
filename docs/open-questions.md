# Open questions

Decisions that need the owner, or that an implementer was unsure about. Each entry gives the context, the options, what the code does now, and where.
When you decide one, record the decision here (or move it into the design doc it belongs to) and delete the entry.

## From step 4

### OQ-01 `State.speed` became `velocity` (a 2D vector)

**Context.** The step-4 implementer renamed the tutorial's `State.speed` to `velocity: float[2]` (vx, vy) to match MAVLink LOCAL_POSITION_NED.
**Options.** (a) Keep `velocity`. (b) Go back to a scalar `speed`.
**Now.** (a). Step 5 depends on it: the planner commands 2D velocities, the state machine uses the speed `|v|` for arrival.
**Where.** `idl/larry.idl` (`State`), `larry.mavlink.translate`.

### OQ-02 E-15: must operator commands be applied in ID order?

**Context.** On the lossy operator link, commands arrive at most once but not in order (`docs/bridges.md` §4).
**Options.**
- (a) The bridge releases commands in ID order and holds back a gap until it fills. Simple for the state machine. But it blocks every command behind a lost one (up to one retry period, 1 s), and it deadlocks if the IDs restart (the MU or the operator restarts: the bridge waits forever for the "missing" IDs).
- (b) The state machine judges each command on its merits in the current phase. Commands that commute (TASK, LEAVE_BASE) work in any order. For the one order that matters (START_UP before LEAVE_BASE), the verdict is TEMPORARILY_REJECTED, and the operator retries later.
- (c) Newest wins per command kind. It fits "set state" commands only; operator commands are events.

**Now (proposal).** (b). It needs no extra state in the bridge and survives restarts. Cost: a reordered LEAVE_BASE waits one retry period, and the operator must treat TEMPORARILY_REJECTED as "retry", not as "done".
**Where.** `larry.nodes.mission.judge`, `larry.mavlink.reliable.Replies`, `fakes.operator.step`; `docs/mission.md` §3.

### OQ-03 Overlays that combine

**Context.** `tests/test_config.py` applied every combination of overlays in sorted file-name order. So `sim_mavlink.toml` had to sort after `sim.toml` and had to repeat all of it.
**Options.** (a) `requires` / `conflicts` keys in the overlay. (b) An explicit list of valid stacks. (c) Keep the naming rule.
**Now.** (a), `requires` only: `[overlay] requires = ["sim.toml"]`. `load` applies required files first, each once. The test now loads each combination in two orders and requires the same result, so shipped overlays commute and no name has to sort before another. `sim_mavlink.toml` is now a diff over `sim.toml`. `conflicts` is not implemented: no two shipped overlays conflict yet.
**Open.** Rename `sim_mavlink.toml` to `mavlink.toml`? The name is no longer forced. I kept it, because the name says that it needs the sim.
**Where.** `larry.config.expand`, `docs/config.md` §2.

## From step 5

### OQ-04 Authority handover: latest-value request + status echo

**Context.** `about-larry.md` §2: "Each handover is an explicit message with an acknowledgement."
**Options.** (a) One-shot commands with acks both ways (MU → CU "take over", CU → MU "complete"). (b) The MU publishes the requested maneuver every tick; the CU echoes the maneuver it executes, with a `done` flag.
**Now.** (b) on the bus. On MAVLink the bridge turns a *change* of the request into one acked `LARRY_CMD_MANEUVER`, and the CU applies the newest ID. (b) survives late-joining processes, and the echo is a continuous acknowledgement.
**Where.** `larry.nodes.mission` (`MANEUVER`), `fakes.nodes.control_unit`, `larry.nodes.cu_bridge`, `fakes.nodes.cu_link`; `docs/mission.md` §2.

### OQ-05 The leave-base maneuver stops before the handover

**Context.** The fake CU drives `leave_distance_m` (3 m) forward, stops, and reports done. Then the MU takes over from standstill.
**Options.** (a) Stop, then hand over (simple; costs a few seconds). (b) Hand over while moving.
**Now.** (a).
**Where.** `fakes.nodes.control_unit.FakeControlUnit.target`.

### OQ-06 ABORT versus RETURN_TO_BASE

**Context.** `about-larry.md` lists both commands but does not define ABORT.
**Now.** ABORT drops the task: at base it goes to IDLE_AT_BASE, outside it goes to RETURN_TO_BASE. RETURN_TO_BASE keeps the task. Both are denied in CONTROLLED_STOP.
**Option.** ABORT could mean "stop here" (CONTROLLED_STOP) instead.
**Where.** `larry.nodes.mission.judge`.

### OQ-07 Leaving CONTROLLED_STOP

**Context.** After the emergency brake, the fake CU latches the brake, and the state machine latches CONTROLLED_STOP. The operator's CLEAR_FAULT has no path to the CU yet (E-16).
**Now.** CLEAR_FAULT is DENIED. A run ends in CONTROLLED_STOP.
**Options.** Implement E-16: the MU forwards CLEAR_FAULT to the CU, the CU releases the brake, and the MU goes to … which phase? READY at base, or RETURN_TO_BASE outside?
**Where.** `larry.nodes.mission.judge`, `fakes.nodes.control_unit`.

### OQ-08 Where the battery reading comes from

**Context.** A real battery is the vehicle's, so the CU would report it (MAVLink SYS_STATUS or BATTERY_STATUS).
**Now.** The sim world publishes `Battery` straight onto the MU bus, like an MU-attached sensor. No MAVLink change was needed. The tutorial's `HealthEvent.BATTERY_IS_LOW` stays unused: the threshold is the MU's decision (R-F-05).
**Option.** Route it through the CU and the CU bridge.
**Where.** `fakes.nodes.sim_world`, `configs/sim.toml`.

### OQ-09 Planner and trajectory in one node

**Context.** `about-larry.md` §3 lists motion planning and trajectory generation as separate nodes.
**Now.** One node, two pure functions (`toward`, `limit_forward`). A straight line has nothing to hand over between two nodes but its two end points, and a second node adds one tick of delay.
**Option.** Split when the planner makes real paths (several segments).
**Where.** `larry.nodes.planner`.

### OQ-10 Sensor geometry and the brake path

**Context.** Larry is a point mass without heading. The ultrasonic and the lidar report the nearest obstacle ahead (+x). The lidar reuses `Distance` (`inf`: nothing in range), not a 72-bin scan.
**Now.** The planner limits only the +x speed. The emergency brake reads the raw ultrasonic, not the fused picture, to keep the brake one hop shorter (R-N-02).
**Option.** A heading in `State` and a scan message, when the sim gets more than one wall.
**Where.** `larry.nodes.planner.limit_forward`, `larry.nodes.obstacle_fusion`, `fakes.nodes.sim_world`.

### OQ-11 The sim world is still called `ultrasonic_sensor`

**Context.** `sim.toml` replaces the base's `ultrasonic_sensor` by changing its `kind`, so the sim world keeps that instance name. It now also publishes the lidar, the battery and the truth.
**Option.** Name it `sim_world`, and disable `ultrasonic_sensor` (`enabled = false`). This changes many test and command lines (`--group ultrasonic_sensor,...`).
**Now.** Unchanged.
**Where.** `configs/sim.toml`, tests, README.

### OQ-12 Message fields are `Any` to the type checker

**Context.** Generated messages are ctypes structures. The checker types their fields as `Any`. Most of the basedpyright warnings come from this.
**Option.** `larry.idl` emits field annotations (for example `phase: int`, `goal: Sequence[float]`) next to `_fields_`.
**Now.** Unchanged. Step 5 made node instances typed (`CheckInitMeta.__call__`), which removed about 190 warnings.
**Where.** `larry.idl` (generator), `larry.messages`.

### OQ-13 Command IDs after a restart

**Context.** IDs come from the sender's `Outbox` and start at 1. The fake CU applies a maneuver command only if its ID is newer than the last one ("newest wins"). The operator bridge remembers answered IDs.
**Risk.** If the MU restarts within the CU's heartbeat timeout (3 s), the CU ignores the new MU's maneuver commands until the IDs pass the old ones. Likewise, a restarted operator's first commands get the old verdicts. (A longer outage is safe: the CU latches a controlled stop.)
**Options.** A session ID in the heartbeat, which resets the receiver's ID memory; or a random start ID.
**Where.** `larry.mavlink.reliable`, `fakes.nodes.cu_link`.

### OQ-14 `PhaseChange` reports the net change of a tick

**Context.** A command and an event can change the phase in the same tick. Example: RETURN_TO_BASE accepted in LEAVE_BASE while still at base gives LEAVE_BASE → IDLE_AT_BASE in one tick.
**Now.** One `PhaseChange` per tick, with the net change.
**Option.** One per step inside the tick.
**Where.** `larry.nodes.mission.MissionStateMachine.step`.

### OQ-15 `sim.toml` has a bus-level operator

**Context.** Without MAVLink there is no operator bridge, so `sim.toml` uses `fake.operator.bus`: scripted commands straight onto `operator_commands`, and a resend on TEMPORARILY_REJECTED.
**Option.** Drop it and run the mission only over MAVLink (`sim_mavlink.toml`).
**Now.** Kept: it tests the state machine without the link, and every scenario runs both ways.
**Where.** `fakes.nodes.operator.FakeBusOperator`.

### OQ-16 `test_monotonic_periodic_does_not_drift` fails on a loaded machine

**Context.** It allows 10 ms of wake-up error. During step 5, on this host, it failed with 10.02 to 10.05 ms, also on the untouched step-4 commit (`8d99d68`). It does not test step-5 code.
**Options.** Loosen the bound (it tests "no drift", which needs a bound that does not grow with k, not 10 ms), or skip it when the load is high.
**Now.** Unchanged.
**Where.** `tests/test_clock.py`.

## From step 6

### OQ-17 R-N-02 in lockstep: "less than" or "at most" one sensor period (E-04)

**Context.** In lockstep each hop is one tick, so sample → brake command is exactly one period $h$ (tested). R-N-02 asks for *less* than one period.
**Options.** (a) R-N-02 reads "at most one sensor period" in lockstep, and "less than one period" free-running. (b) Multi-rate: the brake at twice the sensor rate (E-19); every node then runs at a base step of $h/2$. (c) A same-tick edge sensor → brake (Gauss–Seidel on one edge); it needs an ordered sub-step inside the tick across processes.
**Now (proposal).** (a). No code depends on it; `about-larry.md` is unchanged until the owner decides. Rationale: `enhancements.md` E-04.
**Where.** `docs/about-larry.md` R-N-02, `tests/test_sim.py::test_brake_latency_is_exactly_one_tick`.

### OQ-18 A runner barrier on every tick

**Context.** The runner waits for every process after every tick (`lockstep.md` §6.4). That is one round trip per tick. On this host: about 0.4 ms per tick with 7 to 10 processes, so a 250-tick scenario runs in well under a second, plus process start.
**Options.** (a) Barrier on every tick. (b) Grant a window: the runner grants up to tick $k+w$. Writers can then be $w$ ticks ahead, so the reader buffers must hold $w+1$ ticks (iceoryx2 lockstep readers hold `MAX_DEPTH` = 64 samples). (c) Markers only, no runner (Chandy–Misra); no party owns time, and buffers have no bound.
**Now.** (a). It is the simplest, and it is fast enough.
**Where.** `larry.cosim.Runner.run`.

### OQ-19 The process split is on the command line

**Context.** `cosim --group A,B` (as `launch --group`) says which nodes share a process. The config says what runs and how it is wired, not where.
**Options.** (a) Command line (now). Without `--group`, every node gets its own process. (b) A `[processes]` (or `[computers]`) table in TOML, checked with the graph: for example, a link service must cross computers, and a mission-unit service must not.
**Now.** (a). The demos and tests put the sim world, the fake control unit and `cu_link` in one process (the vehicle "computer").
**Where.** `larry.run.units`, `larry.run.cosim`.

### OQ-20 Lockstep iceoryx2 services differ from free-running ones

**Context.** In `cosim`, each iceoryx2 service is under a per-run namespace (`larry-cosim-<pid>-<hex>/<service>`), carries a user header (`larry::lockstep::Tick`), and has a `<service>.tick` wakeup event. Events become pub-sub services of `larry::lockstep::EventId`, because an iceoryx2 event carries no data to tag with a tick.
So a free-running node cannot join a cosim run, and `iox2 service record` (step 7) of a cosim run sees these services, not the plain ones.
**Options.** (a) Keep the two layouts (now). (b) One layout for both modes: always the user header, events always as pub-sub. This costs a little in free-running mode and changes what foreign iceoryx2 programs see.
**Now.** (a). Step 7 removed the reason to decide: the recorder taps the runner's tick records, not iceoryx2 services, so it sees one layout in every mode (`recording.md` §2). Revisit only if foreign iceoryx2 programs must join a cosim run.
**Where.** `larry.transports.iox.IoxLockstepTransport`.

### OQ-21 Lockstep across real computers

**Context.** The control channel is `tcp://`, and `cosim --external A,B` prints the command for a process that you start by hand (tested on one host). But: (1) in sim, the sim world writes mission-unit sensor services on iceoryx2, so the vehicle process must run on the mission unit's host; (2) each process writes its trace into the runner's temporary directory, a path on the runner's host; (3) the link addresses in `sim_mavlink.toml` are 127.0.0.1.
**Options.** A MAVLink sensor link from the sim world (or E-18 for the bus); traces sent to the runner over the control channel at the end; link addresses per host in an overlay.
**Now.** One host only.
**Where.** `larry.run.cosim`, `configs/sim_mavlink.toml`.

### OQ-22 The frames of one tick share one stamp on a lockstep link

**Context.** The wire has no field for a frame's larry `Header`. `LARRY_TICK` carries one stamp per tick, and the reader gives it to every frame of that tick (`bridges.md` §6). Every bridge stamps its frames with its tick time, so this is exact today.
**Options.** (a) One stamp per tick; a writer with two stamps in one tick gets `LockstepError` (now). (b) A stamp per frame (a marker per frame, or a list in the marker).
**Now.** (a).
**Where.** `larry.transports.udp.LockstepUdpLink`.

## From steps 7 and 8

### OQ-23 Recordings in Foxglove

**Context.** A recording is MCAP, so Foxglove opens it: topics, times, metadata. But the messages are `larry-c` (the C layout, padding included), and Foxglove decodes `omgidl` only with `cdr`. So it shows no fields. The exact bytes are what bit-for-bit replay compares (`Message.__eq__`).
**Options.** (a) `larry-c` only (now). (b) A second channel per port in `omgidl` + `cdr` (or `jsonschema` + `json`), written by the same writer thread: about twice the size and the writer time. (c) An export command: `larry.recording export FILE --foxglove` writes a viewable copy.
**Now.** (a). Proposal: (c), when someone needs to look at a run; the recorder stays cheap.
**Where.** `larry.recording.encode`, `Recorder`.

### OQ-24 No wall time in a recording

**Context.** The MCAP log time is the tick time $t_k$ on the runner's clock: `ManualClock` from 0 in lockstep, `CLOCK_MONOTONIC` in free-running runs. Clocks stay apart from logic, and replay needs only $t_k$. But a free-running recording cannot be placed in calendar time, or aligned with the files of another host.
**Options.** (a) Tick time only (now). (b) The recorder writes one metadata pair (CLOCK_REALTIME, CLOCK_MONOTONIC) at start and at close. Cheap, never seen by a node. Cross-host alignment then depends on E-13.
**Now.** (a).
**Where.** `larry.recording.Recorder`.

### OQ-25 A dropped record ends a node's replay

**Context.** Free-running, the recorder drops a record when its queue (4096 records) is full, so that control never waits. A node's replay needs every tick from `init`, so `read` cuts each node at its first gap. The same holds for a killed process (no footer: the open 64 KiB chunk is lost). No record was dropped in our runs (10 Hz, up to 4 nodes per process).
**Options.** (a) Drop, count, and cut (now). (b) Block (control waits on the disk). (c) Record state snapshots now and then, so a replay can restart after a gap. States are frozen dataclasses, not IDL types, so this needs a state encoding per node.
**Now.** (a).
**Where.** `larry.recording.Recorder.__call__`, `larry.recording._records`.

### OQ-26 A subgraph replay of a free-running run needs one process

**Context.** `replay_subgraph` runs the live nodes in lockstep at one tick sequence. In a free-running `launch`, each process has its own ticks, so live nodes from two processes are an error. Each node still replays alone (`replay_node`), from any recording.
**Options.** (a) Error (now): to replay the MU logic as one subgraph, run it as one `--group`. (b) Merge processes by time: not bit for bit, because cross-process arrival times are not in the recording.
**Now.** (a). The demos and tests run `--group mission,planner,obstacle_fusion,emergency_brake`.
**Where.** `larry.replay.replay_subgraph`.

### OQ-27 What-if replay is open-loop and reports the first divergence only

**Context.** In a what-if replay, the inputs from non-live nodes stay as recorded: the world does not react to the changed outputs. The result is valid up to the first divergence; `Divergence` reports it per live node (port, tick, recorded and replayed values).
**Options.** (a) First divergence per node (now). (b) Also count the diverged ticks, or list every divergence. (c) Closed loop: put the sim world and fakes in the live set. For lockstep and cosim recordings this works today (it is a new sim run with the recorded inputs of the remaining nodes); for a real run, the world is not a node.
**Now.** (a).
**Where.** `larry.replay.first_divergence`, `larry.run.replay`.

### OQ-28 A checked artifact orders the nodes by name

**Context.** `larry.config check -o` writes the artifact with sorted keys. So a run from `--resolved` has its graph, and so its tick records, in name order, not file order. The records are the same, but `trace.digest` depends on their order: `lockstep -O configs/sim.toml --ticks 250` prints `f5291b98803d7b93` from TOML and `3fc71fc87ac290fd` from the artifact. (Found in step 7; older than it.) Recordings keep the file order.
**Options.** (a) Write the artifact without `sort_keys` (the config hash already uses a canonical form). (b) Digest in a canonical order: by tick, then by node name. (c) Leave it; compare digests only between runs from the same source.
**Now.** (c) for `check`; recordings use (a).
**Where.** `larry.config.main`, `larry.trace.digest`, `larry.recording.Recorder`.
