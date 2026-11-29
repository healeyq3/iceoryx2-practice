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
