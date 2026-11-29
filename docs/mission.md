# Mission logic

The mission unit's decisions: phases and authority, the path and the guidance, the obstacle picture, the battery.
Requirements: `about-larry.md` §2, §3, §5. How each node is triggered: `architecture.md` §6.

## 1 Nodes

| Node (kind) | Decides | Module |
|---|---|---|
| `mission` (`mission.state_machine`) | the phase, the guidance authority, the verdict on each operator command | `larry.nodes.mission.state_machine` |
| `planner` (`guidance.straight_line_planner`) | the path: a straight line to the goal, when the goal changes | `larry.nodes.guidance.planner` |
| `trajectory` (`guidance.trajectory`) | the velocity setpoint along the path, at 10 Hz | `larry.nodes.guidance.trajectory` |
| `obstacle_fusion` (`perception.obstacle_fusion`) | the obstacle picture from ultrasonic and lidar | `larry.nodes.perception.obstacle_fusion` |
| `battery_monitor` (`health.battery_monitor`) | Alarm.BATTERY_LOW, once | `larry.nodes.health.battery_monitor` |
| `emergency_brake` (`safety.emergency_brake`) | the brake, and Alarm.OBSTACLE_TOO_CLOSE | `larry.nodes.safety.emergency_brake` |

Each keeps its own state (fields with `init=False`); the trajectory keeps none. The State inputs (`Latest[M]`) give each node the latest vehicle state, mission, path and obstacle picture; no node keeps copies of other nodes' values.
The brake reads the raw ultrasonic samples at their own time t, so R-N-02 holds with no extra node in the path.

## 2 Phases and authority handover

The phase table is `about-larry.md` §2. Each phase fixes the control unit's maneuver (`larry.nodes.mission.state_machine.MANEUVER`):

| Phase | CU maneuver | Guidance authority | Ends when |
|---|---|---|---|
| IDLE_AT_BASE, READY | HOLD | none | START_UP, LEAVE_BASE |
| LEAVE_BASE | LEAVE_BASE | control unit | CU status: LEAVE_BASE, done |
| DRIVE_TO_TASK | FOLLOW_GUIDANCE | **MU** | arrival at the task |
| PARK_AND_UNLOAD | PARK | control unit | UNLOAD_DONE |
| RETURN_TO_BASE | FOLLOW_GUIDANCE | **MU** | arrival at base |
| CONTROLLED_STOP | HOLD | control unit | (clearing: roadmap step 16) |

**The handover is a State plus a status echo.**
- The mission writes `ManeuverRequest` (a State) when the phase changes the maneuver. A reader that starts late sees it at once.
- The control unit reports `ControlUnitStatus { maneuver, done }`. The echo of the requested maneuver is the acknowledgement; `done` reports that LEAVE_BASE or PARK is complete.
- The control unit follows guidance only in FOLLOW_GUIDANCE. So exactly one computer has authority, even if guidance keeps coming.
- Over MAVLink (`bridges.md`), the CU bridge sends a changed request once, as a COMMAND_LONG retried until acked. The CU applies a maneuver command only if its ID is newer than the last one it applied ("newest wins").

**Events** (`MissionStateMachine.advance`, at most one per step, after the commands):
1. Alarm OBSTACLE_TOO_CLOSE (the brake engaged) → CONTROLLED_STOP, from any phase.
2. Alarm BATTERY_LOW, outside the base → RETURN_TO_BASE.
3. LEAVE_BASE, and the CU reports LEAVE_BASE done → DRIVE_TO_TASK.
4. Arrival at the task → PARK_AND_UNLOAD. Arrival at base → IDLE_AT_BASE.

*Arrival* means within `arrive_radius_m` and slower than `arrive_speed_mps`, so the handover to the CU happens near standstill.

`Mission` (a State) is written only when it changes. Its `progress` (task progress in steps of 1 %) never goes backwards within a leg, so the noisy estimate does not make it flicker.

## 3 Commands: verdicts and order

The operator bridge sends each new command ID to the mission as one request (`commands`, request-response). The mission answers in the same step (`judge`); the reply reaches the bridge in the same instant, and the bridge acks with it:

| Verdict (= MAV_RESULT) | When | Operator |
|---|---|---|
| ACCEPTED | valid now; applied | done |
| DENIED | not valid in this phase (e.g. START_UP while driving) | done |
| TEMPORARILY_REJECTED | valid soon: LEAVE_BASE at IDLE_AT_BASE (START_UP can still be on its way) | retries later |

The bridge (`larry.mavlink.reliable.Replies`) re-acks a retransmitted copy with the stored verdict and stays silent while a verdict is pending. TEMPORARILY_REJECTED is not stored, so the operator's next retry is judged again.
So the order of arrival does not matter for the commands that commute (TASK and LEAVE_BASE in either order), and the one order that matters (START_UP before LEAVE_BASE) resolves itself on the next retry.

Other commands: ABORT drops the task (at base: IDLE_AT_BASE; outside: RETURN_TO_BASE). RETURN_TO_BASE keeps it. TASK is accepted until the drive ends; while driving, it re-targets.

## 4 Path and trajectory

- **Planner:** on a mission change, a straight line from the current position to `Mission.goal` (the task, or the base). Invalid when there is no goal.
- **Trajectory, 10 Hz:** steer toward a point `lookahead_m` ahead of the closest point on the line. Speed `min(cruise, sqrt(2 a d), k d)`, with d the distance to the goal: `sqrt(2 a d)` decelerates at `decel_mps2`; the linear part (`approach_gain_per_s`) keeps the final approach stable with the guidance loop's delay.
- **Obstacles:** the sensors look forward (+x). The +x speed is limited so that Larry could stop `obstacle_margin_m` before the fused obstacle. With no fresh picture, Larry does not drive forward. The trajectory only slows down; the emergency brake stops.
- **Stale vehicle state** (control-unit link lost): zero velocity, hold (`about-larry.md` §5).
- Guidance is written only while the mission unit has authority.

## 5 Obstacle fusion and battery

- **Fusion:** the nearest reading over the *fresh* sources (sample age at most `max_age_s`). inf: nothing in range. NaN: no fresh source (unknown, not clear). The stamp is the oldest sample used. A Deadline per sensor makes the picture go to NaN when a sensor goes silent.
- **Battery:** the sim world writes `Battery` (a State) as a sensor-pipeline output; it drains with time and distance. The monitor raises BATTERY_LOW once below `low` (20 %). The mission latches it: it returns to base and denies START_UP and LEAVE_BASE.

## 6 Faults (`about-larry.md` §5)

| Fault | Response | Where |
|---|---|---|
| MU dead / MU heartbeat lost | CU: HOLD, latched | `fakes.nodes.control_unit` (Deadline on its uplink) |
| Obstacle too close | emergency brake; CONTROLLED_STOP | `emergency_brake`, `mission` |
| Battery low | RETURN_TO_BASE | `battery_monitor`, `mission` |
| Operator link lost | continue; every phase that waits for the operator holds; health OPERATOR_LINK_LOST | `operator_bridge` (Deadline), `mission` |
| Control-unit link lost | trajectory holds; health CONTROL_UNIT_LINK_LOST | `cu_bridge` (Deadline), `trajectory`, `mission` |

## 7 Scenarios

| Scenario | Config | Phases | Test |
|---|---|---|---|
| Whole delivery | `sim.toml` (task at 40 m) | IDLE, READY, LEAVE_BASE, DRIVE_TO_TASK, PARK_AND_UNLOAD, RETURN_TO_BASE, IDLE | `tests/test_scenarios.py` |
| Obstacle | `obstacle.toml` (wall at 25 m) | … DRIVE_TO_TASK, CONTROLLED_STOP | same |
| Battery low | `battery_low.toml` (25 % at start) | … DRIVE_TO_TASK, RETURN_TO_BASE, IDLE_AT_BASE | same |
