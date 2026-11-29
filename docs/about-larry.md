# About Larry

Larry is a toy autonomous delivery car.
Larry is a motivating example for a nontrivial nervous system.
Each requirement exists to stress the software design, not to model a real vehicle.
"Mission unit" (MU) is the software in this repo.

## 1 Context

Three computers. Plus a sim in test.

```
┌──────────────┐  MAVLink (lossy)   ┌────────────────────────────┐  MAVLink   ┌──────────────┐
│   Operator   │◄──────────────────►│       Mission unit         │◄──────────►│ Control unit │
│  (computer 3)│                    │  (computer 1, this repo)   │            │ (computer 2) │
└──────────────┘                    │  nodes ↔ iceoryx2 ↔ nodes  │            │ GPS+IMU est. │
                                    │  ▲ ultrasonic   ▲ lidar    │            │ actuators    │
                                    └──┼──────────────┼──────────┘            └──────┬───────┘
                                       │ sensors      │                              │
                                  ┌────┴──────────────┴──────────────────────────────┴─────┐
                                  │  Vehicle and world  (real, or sim world in lockstep)   │
                                  └────────────────────────────────────────────────────────┘
```

- iceoryx2 connects the nodes *inside* the MU.
- MAVLink connects the MU to each other computer. Two bridge nodes do this translation.

## 2 Phases and authority

| Phase | Started by | Guidance authority | Ends when |
|---|---|---|---|
| Idle at base | — | none | operator sends *start up* |
| Ready | operator | none | operator sends *leave base* |
| Leave base | operator | control unit | control unit reports *complete* |
| Drive to task | control unit (handover) | **MU** | MU arrives at the task location |
| Park and unload | MU (handover) | control unit | operator reports *unload done* |
| Return to base | MU, or operator | **MU** | MU arrives at base |
| Controlled stop | any fault (§5) | control unit | operator clears the fault |

At any time, exactly one computer has guidance authority.
Each handover is an explicit message with an acknowledgement.
In the implementation (`mission.md` §2), the MU requests the control unit's maneuver for the phase (HOLD, LEAVE_BASE, FOLLOW_GUIDANCE, PARK). The control unit reports the maneuver it executes; that report is the acknowledgement, and it says when LEAVE_BASE or PARK is complete.
"Arrives" means: within a radius of the goal, and nearly stopped.

## 3 Functional requirements

- **R-F-01** The MU shall read the ultrasonic sensor and the lidar.
- **R-F-02** The MU shall accept vehicle state from the control unit.
- **R-F-03** The MU shall plan a path to the task location and send guidance to the control unit.
- **R-F-04** The MU shall detect an obstacle that is too close and command an emergency brake through the control unit.
- **R-F-05** The MU shall monitor the battery. When the battery is low, the MU shall start *return to base*.
- **R-F-06** The MU shall accept tasks and commands from the operator: *start up*, *leave base*, *task (location)*, *abort*, *return to base*.
  The state machine judges each command in the current phase. The acknowledgement carries its verdict: accepted, denied, or "temporarily rejected, retry" (`mission.md` §3).
- **R-F-07** The MU shall send telemetry to the operator: phase, state, health, task progress.
- **R-F-08** The MU shall run a state machine for the phases in §2.

Nodes (from your sketch; toy level of detail):
control-unit bridge, operator bridge, state machine, sensor readers and processors, motion planning, trajectory generation, fusion.
"Fusion" means a simple obstacle picture from ultrasonic and lidar. It does not repeat the control unit's GPS/IMU estimation.

## 4 Interface requirements

- **R-I-01** Both bridges shall use MAVLink (`pymavlink`).
- **R-I-02** The operator link is lossy and has high latency.
  Every command shall have an ID and an acknowledgement. The sender retries until it gets the acknowledgement.
  Telemetry is latest-value. A lost telemetry message has no effect on the vehicle.
- **R-I-03** Each link shall carry a heartbeat in both directions.

Candidate MAVLink messages (confirm in step 3, the message-definition step): `HEARTBEAT`, `COMMAND_LONG` and `COMMAND_ACK`, `LOCAL_POSITION_NED` (state), `SET_POSITION_TARGET_LOCAL_NED` (guidance), `DISTANCE_SENSOR` (ultrasonic), `OBSTACLE_DISTANCE` (lidar scan, 72 fixed bins).
Messages that common MAVLink does not have (task, phase) go in a custom dialect.

## 5 Faults

| Fault | Detected by | Response |
|---|---|---|
| MU dead or MU heartbeat lost | control unit | controlled stop |
| Obstacle too close | MU | emergency brake (R-F-04) |
| Battery low | MU | return to base (R-F-05) |
| Operator link lost | MU | continue the current task. Hold at the end of the task. |
| Control-unit link lost | MU | hold position. The control unit stops by itself (row 1). |

Obstacle too close also ends the mission phase: the MU goes to *controlled stop* (§2). Implementation of each row: `mission.md` §7.

## 6 Non-functional requirements

Rates are toy defaults. Change them freely.

- **R-N-01** Ultrasonic 10 Hz. Lidar 10 Hz. State from the control unit 50 Hz. Guidance to the control unit 10 Hz. Heartbeats 1 Hz. Telemetry 1 Hz.
- **R-N-02** Brake latency: from the ultrasonic sample to the brake command, less than one sensor period.
- **R-N-03** The MU decision logic shall not read a clock and shall not do I/O (see `to-toss.md`).
- **R-N-04** The MU shall run in lockstep with the control unit and the sim world (see `lockstep.md`).
  An external runner orchestrates the lockstep (§7).
- **R-N-05** The MU shall record its inputs. A replay of a recording shall reproduce the MU outputs exactly.
- **R-N-06** Python only. No asyncio.

## 7 Test configuration (sim)

- The **sim world** integrates the dynamics of Larry and of the other objects in the world.
- The sim world does not make raw sensor data.
  It sends an approximation of the *sensor pipeline output*: the distance to the nearest obstacle (ultrasonic and lidar), and the battery state of charge.
  In sim, the MU sensor reader and processor nodes do not run. The sim output replaces them.
- The **fake control unit** and the **fake operator** are minimal. They are in `src/fakes/`, outside the `larry` package.
- The **external runner** is the lockstep master. It owns sim time and the tick barrier only.
  It does not route data.
- Run as much real software as possible in sim.
  The subsystems talk over their real links: MAVLink between computers, iceoryx2 inside the MU.
- Every cross-component message carries its tick index.
  Each sender emits an end-of-tick marker on each link, also on ticks with no data.
  A receiver starts tick $k$ only when it has the tick $k-1$ marker from each upstream link.
  Implemented in step 6: `lockstep.md` §6, `uv run python -m larry.run cosim`.
- The lossy operator link is emulated with a seeded random generator, so lockstep runs stay reproducible.
- Libraries: `pymavlink`. Common MAVLink messages where possible, plus a small custom dialect.

## 8 Non-goals

- Real planning, control, or estimation. Straight lines and thresholds are sufficient.
- Real street or offroad behavior. At most, the sim has a terrain parameter.
- A real control unit, operator UI, or vehicle. This repo contains minimal fakes for test.
