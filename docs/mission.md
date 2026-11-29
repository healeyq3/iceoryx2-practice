# Mission logic (step 5)

The mission unit's decisions: phases and authority, the path, the obstacle picture, the battery.
Requirements: `about-larry.md` §2, §3, §5. Open decisions: `open-questions.md`.

## 1 Nodes and services

```
 operator ─► operator_bridge ─► operator_commands ─► ┌──────────┐ ─► mission ──────────► planner ─► guidance ─────────┐
           ◄─ (acks, telemetry) ◄─ command_verdicts ◄─│ mission  │ ─► maneuver_request ──────────────────────────────┤
                                     vehicle_state ─►│ (state   │ ─► phase_changes                                  ▼
                               control_unit_status ─►│ machine) │                                          control unit
                                   battery ─────────►│          │◄─ emergency_brake ◄─ emergency_brake ◄─ ultrasonic
                                                     └──────────┘                                           │
            ultrasonic (distance_to_obstacle) ─┬─► obstacle_fusion ─► obstacle ─► planner, operator_bridge   │
            lidar (lidar_distance) ────────────┘                                                            │
```

| Node (kind) | Reads | Writes | Module |
|---|---|---|---|
| `mission` (`mission.state_machine`) | operator commands, vehicle state, CU status, battery, brake | `Mission` and `ManeuverRequest` every tick; `CommandVerdict` per command; `PhaseChange` per change | `larry.nodes.mission` |
| `planner` (`guidance.straight_line`) | `Mission`, vehicle state, `Obstacle` | `Guidance`, only while the MU has authority | `larry.nodes.planner` |
| `obstacle_fusion` (`perception.obstacle_fusion`) | ultrasonic and lidar `Distance` | `Obstacle` every tick | `larry.nodes.obstacle_fusion` |

All three are pure step functions. Each keeps the latest value of its inputs in its state, because a stream delivers only new messages.
The emergency brake (`safety.emergency_brake`) is unchanged. It stays on the direct ultrasonic path, one hop shorter than the fused path (R-N-02, E-04).

## 2 Phases and authority handover

The phase table is `about-larry.md` §2. Each phase fixes the control unit's maneuver (`larry.nodes.mission.MANEUVER`):

| Phase | CU maneuver | Guidance authority | Ends when |
|---|---|---|---|
| IDLE_AT_BASE, READY | HOLD | none | START_UP, LEAVE_BASE |
| LEAVE_BASE | LEAVE_BASE | control unit | CU status: LEAVE_BASE, done |
| DRIVE_TO_TASK | FOLLOW_GUIDANCE | **MU** | arrival at the task |
| PARK_AND_UNLOAD | PARK | control unit | UNLOAD_DONE |
| RETURN_TO_BASE | FOLLOW_GUIDANCE | **MU** | arrival at base |
| CONTROLLED_STOP | HOLD | control unit | (clear: not yet, E-16) |

**The handover is a latest-value request plus a status echo.**
- The MU publishes `ManeuverRequest` every tick. The CU executes the latest one.
- The CU publishes `ControlUnitStatus { maneuver, done }` every tick. The echo of the requested maneuver is the acknowledgement. `done` reports that LEAVE_BASE or PARK is complete.
- The CU follows guidance only in FOLLOW_GUIDANCE. So exactly one computer has authority, even if a guidance source publishes all the time (`guidance.cruise` does).
- On a maneuver change, the CU drops its old setpoint.

Over MAVLink (`docs/bridges.md`), the CU bridge sends a changed request once, as `COMMAND_LONG LARRY_CMD_MANEUVER`, retried until acked. The CU applies a maneuver command only if its ID is newer than the last one it applied ("newest wins"). The status goes back as `LARRY_CU_STATUS` every tick.

*Why latest value, and not a one-shot command?* A free-running CU process can start late, and iceoryx2 streams have no history. A request repeated every tick reaches it anyway. The bridge turns "the value changed" into one reliable command, where the link needs it.

**Events** (`MissionStateMachine.advance`, at most one per tick, after the commands):
1. The emergency brake engaged → CONTROLLED_STOP (from any phase).
2. Battery low, outside the base → RETURN_TO_BASE.
3. LEAVE_BASE, and the CU reports LEAVE_BASE done → DRIVE_TO_TASK.
4. Arrival at the task → PARK_AND_UNLOAD. Arrival at base → IDLE_AT_BASE.

*Arrival* means within `arrive_radius_m` and slower than `arrive_speed_mps`, so the handover to the CU happens near standstill. (With the planner's linear final approach, §4, the speed condition changes little: Larry stops about 0.2 m past the base over MAVLink, with or without it.)

## 3 Commands: verdicts and order (E-14, E-15)

The state machine judges each command on its own merits in the current phase (`judge`). The answer is a `CommandVerdict`:

| Verdict (= MAV_RESULT) | When | Operator |
|---|---|---|
| ACCEPTED | valid now; applied | done |
| DENIED | not valid in this phase (e.g. START_UP while driving) | done |
| TEMPORARILY_REJECTED | valid soon: LEAVE_BASE at IDLE_AT_BASE (START_UP can still be on its way) | retries later |

The operator bridge acks each command with its verdict (`larry.mavlink.reliable.Replies`):
- a new command ID goes on the bus once; the ack waits for the verdict (one or two ticks);
- a retransmitted copy gets the stored verdict again;
- a copy that arrives while the verdict is pending gets no ack (the operator retries);
- TEMPORARILY_REJECTED is not stored, so the operator's next retry is delivered and judged again.

So the order of arrival does not matter for the commands that commute (TASK, LEAVE_BASE in either order), and the one order that matters (START_UP before LEAVE_BASE) resolves itself on the next retry. `tests/test_mavlink.py` has a seeded run where LEAVE_BASE overtakes START_UP.
Other command semantics: ABORT drops the task (at base: back to IDLE_AT_BASE; outside: RETURN_TO_BASE). RETURN_TO_BASE keeps it. TASK is accepted until the drive ends; while driving, it re-targets.

## 4 Planner and trajectory

`guidance.straight_line`, pure functions `toward` and `limit_forward`:
- **Plan:** a straight line from the current position to `Mission.goal` (the task, or the base).
- **Trajectory:** speed `min(cruise, sqrt(2 a d), k d)` along the line, with $d$ the distance to go. `sqrt(2 a d)` decelerates at `decel_mps2`. The linear part (`approach_gain_per_s`) keeps the final approach stable with the loop delay (4 ticks over MAVLink). Without it, Larry oscillates about the goal.
- **Obstacles:** the sensors look forward (+x). The +x speed is limited so that Larry can stop `obstacle_margin_m` before the fused obstacle at `obstacle_decel_mps2`. With no fresh picture, Larry does not drive forward. The planner only slows down. The emergency brake stops.
- **Stale vehicle state** (CU link lost): zero velocity, hold position (`about-larry.md` §5).

`guidance.cruise` has the same `guidance` port. A config can swap the kinds.

## 5 Obstacle fusion

The nearest reading over the *fresh* sources (sample age ≤ `max_age_s`): a conservative minimum. `inf` means nothing in range. NaN means no fresh source: unknown, not clear. `sources` is a bitmask. The header stamp is the oldest sample used (an estimate carries the time of its data, E-12).

## 6 Battery

The sim world publishes `Battery { charge }` as a sensor-pipeline output. It drains with time and distance. The state machine latches *battery low* below `battery_low` (20 %). Then it returns to base, and denies START_UP and LEAVE_BASE.

## 7 Faults (`about-larry.md` §5)

| Fault | Response | Where |
|---|---|---|
| MU dead / MU heartbeat lost | CU: zero guidance and HOLD, latched | `fakes.nodes.cu_link` (step 4) |
| Obstacle too close | emergency brake; phase CONTROLLED_STOP | `emergency_brake`, `mission` |
| Battery low | RETURN_TO_BASE | `mission` |
| Operator link lost | continue; every phase that waits for the operator holds | by design (no code) |
| Control-unit link lost | planner holds; health flag CONTROL_UNIT_LINK_LOST | `planner`, `mission` |

## 8 Scenarios

| Scenario | Config | Phases | Test |
|---|---|---|---|
| Obstacle: leave base, drive, brake | `sim.toml` (wall at 25 m, task at 40 m) | READY, LEAVE_BASE, DRIVE_TO_TASK, CONTROLLED_STOP | `test_sim.py`, `test_mavlink.py` |
| Battery low | `battery_low.toml` (25 % at start) | … DRIVE_TO_TASK, RETURN_TO_BASE, IDLE_AT_BASE | `test_sim.py`, `test_mavlink.py` |
| Whole delivery | override in `test_sim.py` | … PARK_AND_UNLOAD, RETURN_TO_BASE, IDLE_AT_BASE | `test_sim.py` |

Each runs with or without MAVLink (`-O configs/sim_mavlink.toml`), and gives identical traces on the memory, iceoryx2 and ZMQ transports.

```sh
uv run python -m larry.run lockstep -O configs/sim.toml --ticks 250 --show mission.transitions --show emergency_brake
uv run python -m larry.run lockstep -O configs/battery_low.toml --ticks 300 --show mission.transitions
uv run python -m larry.run lockstep -O configs/sim_mavlink.toml -O configs/battery_low.toml --ticks 300 --show mission.transitions --show mission.verdicts
```

## 9 No new port kind (E-03)

Step 5 needs no request-response or blackboard port.
- **Request-response.** The verdict is a reply, but it travels as a stream (`command_verdicts`) keyed by command ID. In lockstep, a request-response pair is two streams anyway. The bridge must also keep the verdicts, to re-ack retransmissions, so a call-and-return port would not remove that state.
- **Blackboard.** `Mission`, the vehicle state and the obstacle picture are latest values. Each reader keeps the last one in its state: one line per input. A blackboard port would remove those lines, but it adds a port kind on three transports and a second delivery semantics (state, not messages) to record and replay.
- **Trigger to revisit:** many nodes need the same slow-changing value (global config, maps), or a reader must see a value that was published before it started (a late joiner).
