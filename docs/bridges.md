# Bridges: MAVLink to the control unit and the operator

## 1 Problem

A bridge translates between iceoryx2 services inside the mission unit and MAVLink on a link to another computer (`about-larry.md` §1, R-I-01).
A bridge does I/O, on a socket. A node is a pure step function: no I/O, no clock (`lockstep.md` §1, R-N-03).
We need both properties:
- the bridge logic (translation, ack and retry, heartbeats, fault detection) runs in lockstep, in tests, and later in replay;
- in deployment, the bytes really go over UDP.

## 2 Decision: link services carry frames; transports do the I/O

```
            pure step functions                        I/O (runner-level adapters)
 ┌──────────────────────────────────────┐
 │ cu_bridge (larry node)               │   uplink    ┌─────────┐  UDP   ┌─────────┐   uplink   ┌──────────────────┐
 │  guidance, brake ─► encode ──────────┼────────────►│ UdpLink │───────►│ UdpLink │───────────►│ cu_link (fake)   │
 │  vehicle_state ◄─ decode ◄───────────┼─────────────│ + Lossy │◄───────│ + Lossy │◄───────────│  ... fake CU     │
 │  ack/retry, heartbeat state in State │   downlink  └─────────┘        └─────────┘  downlink  └──────────────────┘
 └──────────────────────────────────────┘
```

- **A link service** is one direction of one link. It is a stream of `larry::MavlinkFrame` (one MAVLink v2 frame, at most 280 bytes; `idl/larry.idl`).
  It is declared like any service, plus an entry in `[links]` with a UDP address and optional seeded loss (`configs/sim_mavlink.toml`).
- **A bridge is an ordinary node.** Its link ports read and write frames. Its step decodes the frames that arrived, updates its protocol state (the outbox of unacknowledged commands, the peer's last heartbeat), and encodes the frames to send.
  All of it is pure. The protocol state is frozen values in the node's state (`larry.mavlink.reliable`).
- **The runner decides where a link service goes** (`larry.run.with_links`):
  - free-running (`node`, `group`, `launch`): `Routed` sends link services to `UdpLink` and everything else to iceoryx2;
  - lockstep: link services stay on the in-process transport, so the MU, the control unit, the sim world and the operator run deterministically in one process;
  - lockstep across processes (`cosim`): link services go to `LockstepUdpLink` (§6), the rest to `IoxLockstepTransport`.

  Either way, `Lossy` drops the writer's frames with a seeded generator.

So the I/O is in transports (`larry.transports.udp`, `larry.transports.link`), which is where the iceoryx2 and ZMQ I/O already is. No node opens a socket.

**Alternatives considered.**
- *The bridge node owns the socket.* This is simple, but the step is no longer a function of its inputs. Lockstep, replay and tests would need a fake socket.
- *A MAVLink transport that translates larry messages itself* (a `Guidance` port maps to SET_POSITION_TARGET_LOCAL_NED). Then the ack and retry state, heartbeats and fault detection would live inside a transport. They are logic, so they would not be in any tick record, and a replay could not reproduce them. Commands need IDs and acks, and nodes cannot express that through a plain stream port.
- *Chosen:* translation and protocol in the node, bytes in the transport. The cost is one fixed-size `MavlinkFrame` message (296 bytes) and `[links]` in the config.

**What this buys.**
- The whole three-computer system runs in lockstep in one process, including the seeded loss on the operator link (`tests/test_mavlink.py`). The traces are identical on the memory, iceoryx2 and ZMQ transports, and across processes over iceoryx2 and UDP (`tests/test_cosim.py`).
- A recording (`recording.md`) holds the frames that the bridge read from its link: exactly the bytes that arrived, after the loss. The bridge then replays bit for bit.
- The datagrams are plain MAVLink. A real control unit or ground station can be on the other end of a `UdpLink`.

## 3 The wire format: `idl/larry_mavlink.xml`

Generated with `uv run python -m larry.mavlink.gen` into `src/larry/mavlink/dialect.py`, which is committed. `tests/test_mavlink.py` checks that the generated file is fresh, like `larry.idl`.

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
- **Frame.** larry's local frame is MAVLink LOCAL_NED without z: x north/forward, y east/right. `State` and `Guidance` map directly.
- **Time.** `Header.stamp_ns` ↔ `time_boot_ms`: milliseconds, uint32. The receiver undoes the wrap at 49.7 days with its own `t` (`codec.from_ms`). This assumes one clock for both sides (one host, or lockstep sim time). Across computers this needs TIMESYNC (E-13). COMMAND_LONG has no time field: a received command is stamped with the receive tick.
- **Ids.** MU = system 1, component ONBOARD_COMPUTER. Control unit = system 2, AUTOPILOT1. Operator = system 255, MISSIONPLANNER.

## 4 Link protocols

| | Control-unit link | Operator link |
|---|---|---|
| MU → peer | guidance every tick (latest value); brake and maneuver changes as commands; HEARTBEAT 1 Hz | telemetry every `telemetry_s` (LOCAL_POSITION_NED + LARRY_STATUS, latest value); acks with the state machine's verdict; HEARTBEAT 1 Hz |
| peer → MU | LOCAL_POSITION_NED and LARRY_CU_STATUS every tick (R-F-02); acks; HEARTBEAT 1 Hz | commands (R-F-06); HEARTBEAT 1 Hz |
| Loss | none configured (UDP, so it can still drop) | 30 % each way in `sim_mavlink.toml`, seeded |
| Commands | brake: retry every 0.3 s until acked | retry every 1 s until acked (slow, lossy link) |

**Commands** (`larry.mavlink.reliable`, R-I-02):
- The sender's `Outbox` sends a new command at once and retries every `retry_s` until acknowledged. There is no retry limit; the requirement is "until acknowledged".
- The receiver acknowledges every copy, because the ack can be lost too. Its `Inbox` delivers each ID once.
- Delivery is **not in order**: under loss, command 3 can arrive before command 2 (seen in `test_commands_are_judged_once_and_acked_with_the_verdict_under_seeded_loss`). The ID identifies a command.
- **Operator commands** (step 5, E-14, E-15): the operator bridge acks with the state machine's verdict, one or two ticks after delivery (`Replies`). It re-acks copies with the stored verdict. TEMPORARILY_REJECTED is not stored, so the operator's retry is judged again. `mission.md` §3.
- **Maneuver commands** (the handover, `mission.md` §2) are "set state": the CU applies one only if its ID is newer than the last one it applied. The CU bridge sends one only when the requested maneuver changes.

**Heartbeats and faults** (R-I-03, `about-larry.md` §5):
- *MU heartbeat lost → the control unit makes a controlled stop* (`fakes.nodes.cu_link`). After `heartbeat_timeout_s` (3 s) without an MU heartbeat, the fake CU ignores MU guidance and commands zero velocity. It decelerates at its normal limit, gentler than the emergency brake. The stop latches. Clearing it is the operator's job (`about-larry` §2), and the fakes do not model that path yet.
  Before the first MU heartbeat, the CU holds still: "not connected yet" is not "lost".
- *Control-unit link lost → the MU holds position*: the vehicle state goes stale, the planner commands zero velocity, and the state machine reports CONTROL_UNIT_LINK_LOST. *Operator link lost → the MU continues its task*: every phase that waits for the operator holds the vehicle anyway (`mission.md` §7).
- On heartbeat loss, the fake CU also forces HOLD, so its own maneuvers (LEAVE_BASE) stop too.

## 5 The seeded lossy-link emulator

`larry.transports.link.Lossy` drops each write to a lossy service with probability `loss`. The generator is seeded by `"{seed}/{service}"`, and string seeds are stable across runs and processes.
A service has exactly one writer. In lockstep the writes come in a fixed order, so the drops are the same on every run (tested).
In a free-running run the drop sequence is the same, but which message meets which drop depends on timing.
The emulator sits on the writer side, so a free-running process applies the loss for the links it writes. The operator CLI applies it too.

## 6 Lockstep across MAVLink (step 6)

Cross-process lockstep (`lockstep.md` §6) needs, on every link (`about-larry.md` §7):
1. every message carries its tick index, and
2. an end-of-tick marker per tick, also on ticks with no data, so a receiver knows that it has *all* of tick $k-1$.

Implemented in `larry.transports.udp.LockstepUdpLink`, as the step-4 sketch proposed, with one addition (the stamp):
- **The marker is a transport concern**, as with ZMQ and iceoryx2 (`TickSync.end_tick`). The bridge never sees it.
  After the tick's frames, the writer sends `LARRY_TICK { uint64 tick; int64 stamp_ns; uint16 frames; }` (id 41002, from system 250, component SYSTEM_CONTROL).
  The reader releases tick $k$'s frames when the marker for $k$ has arrived, and it checks that `frames` frames came before it.
- **The tick index** is in the marker only. The marker brackets the frames, so frames need no per-frame stamp. `time_boot_ms` is not enough: it is milliseconds and wraps.
- **The stamp (new).** A `MavlinkFrame` has a larry `Header` that the wire does not carry. Free-running, a frame off the wire has `stamp_ns = 0`. In lockstep that would make the reader's input differ from the in-process run, so the traces would not be equal. Every bridge stamps its frames with its tick time, so the marker carries that one stamp, and the reader restores it. A writer that stamps two frames of one tick differently gets `LockstepError`.
- **Lossy links.** Emulated loss is applied *before* the frames reach the link (`Lossy` wraps the writer), and the marker counts only the frames that survived. So the real transport underneath must be reliable in lockstep: UDP on loopback. A real loss gives `LockstepError` (count mismatch or marker gap), never a silent difference.
- **Heartbeats and timeouts** are functions of the tick time `t`, so they behave identically under the runner. Clock alignment (E-13) is exact in lockstep: every process uses the runner's $t_k$.
- **A real peer** would see `LARRY_TICK` as an unknown message and ignore it. Only lockstep runs send it.

Inside the mission unit, iceoryx2 carries the same information differently: the tick goes in the iceoryx2 user header of every sample, and the marker is a sample with `end = 1` (`larry.transports.iox.IoxLockstepTransport`).

## 7 Running

```sh
# the whole system in one process, deterministic, with 30% seeded loss on the operator link:
uv run python -m larry.run lockstep -O configs/sim_mavlink.toml --ticks 250 --show mission.transitions --show mission.verdicts --show cu_link.brake

# free-running: MU nodes one process each (iceoryx2), the fake vehicle (sim world + fake CU + its
# MAVLink side) as one process, the scripted operator; links over UDP on 127.0.0.1:14601-14604:
uv run python -m larry.run launch -O configs/sim_mavlink.toml --group ultrasonic_sensor,control_unit,cu_link --seconds 25 --show mission.transitions --show emergency_brake

# with an interactive operator instead of the scripted one (two terminals):
uv run python -m larry.run launch -O configs/sim_mavlink.toml --group ultrasonic_sensor,control_unit,cu_link --exclude operator
uv run python -m fakes.operator_cli -O configs/sim_mavlink.toml      # type: start_up, task 40 0, leave_base, ...

# lockstep across processes: the same trace as the one-process run (compare the `trace` digests).
# Vehicle (sim world + fake CU + its MAVLink side) in one process, every other node in its own:
uv run python -m larry.run cosim -O configs/sim_mavlink.toml --ticks 250 --group ultrasonic_sensor,control_unit,cu_link --show mission.transitions

# heartbeat loss, by hand: run the MU's control-unit bridge in its own terminal and stop it (Ctrl+C);
# about 3 s later the vehicle makes a controlled stop.
uv run python -m larry.run launch -O configs/sim_mavlink.toml --group ultrasonic_sensor,control_unit,cu_link --exclude cu_bridge --show ultrasonic_sensor
uv run python -m larry.run node cu_bridge -O configs/sim_mavlink.toml
```
