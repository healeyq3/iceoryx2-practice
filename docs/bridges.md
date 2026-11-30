# Bridges: MAVLink to the control unit and the operator

## 1 Decision: frames are messages; the bridges are pure nodes

A bridge's logic (translation, ack and retry, heartbeats, link-loss detection) is logic: it must run in sim and replay exactly.
So `cu_bridge` and `operator_bridge` are ordinary pure nodes (`larry.nodes`). Their link ports carry `MavlinkFrame` messages on Stream services; they never touch a socket.

What carries the frames is not the bridge's business:

| | Carrier of the frames | Where |
|---|---|---|
| vehicle, or real time on one machine | a UDP link adapter per `[links.X]`: it sends each frame of its `tx` stream as one datagram to `peer`, and writes each frame it receives from `peer` to its `rx` stream (`external`). A datagram of several frames is split (`codec.split_frames`). Real time only. | `runtime/udp.py`, `configs/udp.toml` (both links over localhost) |
| sim and real time with fakes | `fake.link` nodes: latency, jitter and seeded loss, then the peer's fake | `fakes/nodes/link.py`, `configs/sim.toml` |

A link's delay is a property of the link, so it lives in the node that models the link, in logical time (a wake-up, `wake_at_ns()`, at each delivery). This is the one place where a write reaches its reader later than its stamp (`lockstep.md` §5).
The first pass (tag `first-pass`) needed end-of-tick markers (`LARRY_TICK`) to run links in lockstep; with the conductor (`lockstep.md` §7) a link is just two more nodes, and the marker is gone.

## 2 The wire format: `idl/larry_mavlink.xml`

Generated with `uv run larry gen` into `src/larry/mavlink/dialect.py`, which is committed. `tests/test_mavlink.py` checks that the generated file is fresh, like `larry.idl.generator`.

| Part | Content | Why |
|---|---|---|
| `<include>minimal.xml</include>` | HEARTBEAT, MAV_TYPE, MAV_COMPONENT, ... | from pymavlink; the generator copies it next to our XML |
| copied from `common.xml` | LOCAL_POSITION_NED (32), COMMAND_LONG (76), COMMAND_ACK (77), SET_POSITION_TARGET_LOCAL_NED (84); subsets of MAV_RESULT, MAV_FRAME, POSITION_TARGET_TYPEMASK | see below |
| Larry | MAV_CMD 41000–41006 (operator commands), 41050 (emergency brake), 41051 (maneuver: authority handover); LARRY_PHASE; LARRY_MANEUVER; LARRY_HEALTH; LARRY_STATUS (id 41000); LARRY_CU_STATUS (id 41001) | not in common (`about-larry.md` §4) |

**Why copy instead of including `common.xml`.** A dialect that includes `common.xml` generates a 1.8 MB Python module. Our dialect generates 112 KB.
A test checks every copied message against pymavlink's own `common` dialect: id, field names, types, wire format, and CRC extra. A peer that speaks `common` decodes our frames (tested).
Adding another common message is a copy plus one entry in that test.
The Larry ids are unused in pymavlink's `all.xml` (2.4.50; tested).

Not used yet: `DISTANCE_SENSOR` and `OBSTACLE_DISTANCE`. The ultrasonic sensor and the lidar attach to the MU itself (`about-larry.md` §1), so their data never crosses a bridge. Add them to the copy when the operator telemetry needs them.

**Conventions.**
- **Command ID.** Every COMMAND_LONG carries its ID in `param1`. That is exact as a float below $2^{24}$; IDs wrap from $2^{24}-1$ to 1. COMMAND_ACK echoes it in `result_param2`. `confirmation` counts retransmissions (the MAVLink convention).
- **Task location.** `LARRY_CMD_TASK` puts the location in `param5` and `param6` (x, y), as MAVLink commands do with positions.
- **Guidance** is SET_POSITION_TARGET_LOCAL_NED with a velocity-only `type_mask` in `MAV_FRAME_LOCAL_NED`. The receiver rejects any other mask.
- **Frame.** larry's local frame is MAVLink LOCAL_NED without z: x north/forward, y east/right. `VehicleState` and `Guidance` map directly.
- **Time.** `Header.stamp_ns` ↔ `time_boot_ms`: milliseconds, uint32. The receiver undoes the wrap at 49.7 days with its own `t_ns` (`codec.from_ms`). This assumes one clock for both sides (one host, or sim time). Across computers this needs TIMESYNC (`enhancements.md` E-13). COMMAND_LONG has no time field: a received command is stamped with the receive time.
- **Ids.** MU = system 1, component ONBOARD_COMPUTER. Control unit = system 2, AUTOPILOT1. Operator = system 255, MISSIONPLANNER.

## 3 Link protocols

| | Control-unit link | Operator link |
|---|---|---|
| MU → peer | guidance at 10 Hz (latest setpoint); brake and maneuver changes as commands; HEARTBEAT 1 Hz | telemetry every `telemetry_s` (LOCAL_POSITION_NED + LARRY_STATUS); acks with the state machine's verdict; HEARTBEAT 1 Hz |
| peer → MU | LOCAL_POSITION_NED and LARRY_CU_STATUS at 50 Hz (R-F-02); acks; HEARTBEAT 1 Hz | commands (R-F-06); HEARTBEAT 1 Hz |
| Model in sim | 2 ms, no loss | 150 ms + up to 100 ms jitter, 20 % loss each way, seeded |
| Command retry | 0.3 s until acked (`wake_at_ns()`) | 1 s until acked |

How each bridge is triggered: `architecture.md` §6.

**Commands** (`larry.mavlink.reliable`, R-I-02):
- The sender's `Outbox` sends a new command at once and retries every `retry_s` until acknowledged. There is no retry limit; the requirement is "until acknowledged". The bridge asks to be woken at the next retry (`wake_at_ns()`, larry.core.node.AbstractWakingNode).
- The receiver acknowledges every copy, because the ack can be lost too. Its `Inbox` delivers each ID once.
- Delivery is **not in order**: under loss or jitter, command 3 can arrive before command 2. The ID identifies a command.
- **Operator commands:** a new command ID becomes one request to the state machine (a Request client: `commands`). The verdict comes back as the reply in the same instant, and the bridge acks with it (`Replies`). It re-acks copies with the stored verdict, and stays silent while a verdict is pending. TEMPORARILY_REJECTED is not stored, so the operator's retry is judged again.
- **Maneuver commands** (the authority handover) are "set state": the CU applies one only if its ID is newer than the last one it applied. The CU bridge sends one only when the `maneuver` State changes.

**Heartbeats and faults** (R-I-03, `about-larry.md` §5):
- *MU heartbeat lost → the control unit makes a controlled stop* (`fakes.nodes.control_unit`, a `Deadline` on its uplink). It holds and latches. Before the first MU heartbeat it holds too: "not connected yet" is not "lost".
- *Control-unit link lost → the MU holds position*: a `Deadline` on `cu_bridge`'s downlink sets `cu_link` not connected; the vehicle state goes stale, the trajectory commands zero velocity, and the mission reports CONTROL_UNIT_LINK_LOST.
- *Operator link lost → the MU continues its task*: `operator_link` not connected, health OPERATOR_LINK_LOST; every phase that waits for the operator holds anyway.

## 4 Running

```sh
# the whole system, sim, 15 processes, seeded loss on the operator link:
uv run larry sim configs/larry.toml -O configs/sim.toml --until 90 --show mission --show operator_bridge
# the same in real time:
uv run larry real configs/larry.toml -O configs/sim.toml --duration 30 --show mission
```
