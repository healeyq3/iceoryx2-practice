# Recording and replay

Steps 7 and 8. Requirement R-N-05 (`about-larry.md`): the MU records its inputs, and a replay of a recording reproduces the MU outputs exactly.

## 1 What to record

A node is a step function, $(x^{k+1}, y^k) = f(x^k, u^k, t_k)$ (`lockstep.md` §1).
If we record $u^k$ and $t_k$ for each tick, the node code reproduces $y^k$ and $x^k$ from $x^0$.
The runner already has these values: the `TickRecord` (`larry.runtime`) holds what one node read and wrote at one tick.
So the recorder is an `on_tick` hook, and it records tick records, not transport samples.

## 2 Two recorders compared

We ran `iox2 service record` (iceoryx2-cli 0.10.1, already installed in `~/.cargo/bin`) against a free-running `launch` of `configs/larry.toml`, in both formats (`HUMANREADABLE`, `IOX2DUMP`).
We also read its `--help` for `record` and `replay`.

| | `iox2 service record` | `larry.recording` (MCAP) |
|---|---|---|
| Taps | one iceoryx2 service, as an extra subscriber. One recorder process per service. | the runner: each node's `TickRecord`. One file per process. |
| Records | what the *writer* published | what each *reader* read at each tick, and what each node wrote |
| Events | not supported (`--messaging-pattern` has only `PUBLISHSUBSCRIBE`; `distance_alarms` fails: "unable to access service") | yes, as event ids per tick |
| Other transports | iceoryx2 only. Not ZMQ, UDP links, or the in-memory bus (`lockstep`). | every transport and every mode (it does not see the transport) |
| Timing | milliseconds since the recorder started (polls every 1 ms by default) | tick index $k$ and tick time $t_k$ (ns), exactly as the node saw them |
| Type info | type name, size, and alignment (`larry::Distance`, 24, 8). No fields. | the canonical IDL definition of each type, and the resolved config artifact with its hashes |
| Format | TOML header + hex dump per sample, or a binary dump | MCAP: chunked, zstd, indexed, CRCs |
| Tooling | `iox2 service replay` republishes in real time (×factor) | `python -m larry.recording info`, `larry.run replay`; Foxglove and the `mcap` CLI open the file (see §6) |
| Lockstep runs | sees the `cosim` layout (namespaced services, user header, wakeup events; OQ-20) | the same records as a single-process run |

A reader's input is not the writer's output: depth drops the oldest samples, events collapse, the link loses frames, and in a free-running run a sample arrives before or after a read.
A per-service recorder cannot say which samples a node got at which tick, so its recording does not reproduce the node.

**Decision.** MCAP, written from the `on_tick` hook. E-08 is decided: the CLI is installed and useful to inspect a live system (`service list`, `service details`, `service hz`), but it does not record for replay.

## 3 The recorder (`larry.recording`)

- **Hook.** `Recorder` is an `OnTick`. The node code does not change. The tick thread only puts the record on a bounded queue (4096 records). A writer thread encodes it and writes it. Messages are owned copies (`larry.ports`), so they can be encoded later.
- **Back-pressure.** Free-running: when the queue is full, the recorder drops the record and counts it per node; control does not wait. Lockstep (simulated time): it waits.
- **File.** One MCAP file per process, `DIR/<unit>.mcap` (`<unit>`: the node, the group `a,b,c`, or `lockstep`). Metadata `larry.recording`: format, run id, unit, mode, clock, byte order. Metadata `larry.artifact`: the resolved config artifact (`larry.config`). One channel per port (`/<node>/in/<port>`, `/<node>/out/<port>`). One message per port per tick: log time $= t_k$, sequence $= k$, data = the items of the tick, each as `bytes(msg)` (padding included, as `Message.__eq__` compares), events as `uint32` ids. Schema encoding `larry-idl` (the canonical definition, `larry.messages.SCHEMAS`), message encoding `larry-c`.
- **Checks on read.** One run id. The artifact against this code (config hash, schema hashes; `config.from_artifact`). Every channel's schema text against `SCHEMAS`. Every channel against a port of the recorded config. A mismatch is an error, never a silent misread (`idl.md`, "Schema evolution and replay").
- **A killed process** leaves no footer. `read` keeps the complete ticks before the first gap and counts the rest as cut. Chunks are 64 KiB, so the loss is at most about 5 s of one process.

Recording in every mode: add `--record DIR` to `node`, `group`, `lockstep`, `launch`, or `cosim`. `launch` and `cosim` pass the directory and one run id to each process, and refuse a directory that already holds a recording.

**Overhead** (this host, `configs/sim_mavlink.toml`, 10 nodes, lockstep on the memory bus, 500 ticks):

| | per tick |
|---|---|
| tick thread, per record (`queue.put`) | 0.5 µs |
| lockstep loop, no recording | 126 µs |
| lockstep loop, recording | 165 µs (+40 µs: the writer thread holds the GIL part of the time) |
| writer thread, total | about 125 µs (12 µs per record: encode, MCAP, zstd) |

Free-running at 10 Hz, the recording costs about 0.1 % of a period per process. A 25 s `launch` of `configs/sim.toml` with recording: 0 late, 0 missed ticks in every process. Size: about 1.4 kB per tick for 10 nodes (350 kB for 250 ticks).

## 4 Replay (`larry.replay`)

Replay is lockstep with some $f_i$ replaced by a log (`lockstep.md` §4).

- **`replay_node`.** One node, from its own recorded inputs, at the recorded tick times. Pure: no transport, no clock. It is valid for *every* recording, free-running ones included, because the recording holds what the node read, whatever the arrival times were.
- **`replay_subgraph`.** The `live` nodes run together in lockstep (`run_ticks`) on an in-memory bus, at the recorded ticks. The other nodes do not run. A live node's port on a service that a non-live node writes reads the live node's own recorded reads (`Scripted`, a transport adapter; the node does not see it). Live-to-live traffic goes over the bus, one tick per hop. This is the recorded run only if the live nodes shared one tick sequence: one lockstep run (`lockstep`, `cosim`), or one `group` process. Other sets are an error. A link between two live nodes in a free-running recording is an error too (UDP delivers whenever it does).

  Per reader, not per writer: in a free-running group, the group reads its nodes one after another, so two readers of one service can get different samples. A replayed *writer* cannot reproduce both reads. (The first implementation replaced the outside nodes by stand-ins that wrote the recorded values. It failed on 3 of 8 free-running test runs.)
- **Check.** Each replayed record must equal the recorded one, bit for bit (`Message.__eq__` compares bytes). `Divergence`: the first tick and port (`in.<port>` or `out.<port>`) that differ.
- **What-if.** Replay with another config (`-O` overlay or `--set KEY=VALUE` over the recorded config). It must say so (`what_if=True`); otherwise a config other than the recorded one is an error. A node whose ports or wiring change is an error. The outside inputs stay as recorded: the replay is open-loop. So the result is trustworthy until the first divergence (`to-toss.md`, "log that divergence time"), and after it the world no longer reacts to the new outputs.

## 5 Demo

```sh
uv run python -m larry.run launch -O configs/sim.toml --seconds 25 --show none --group mission,planner,obstacle_fusion,emergency_brake --record build/rec
uv run python -m larry.run replay build/rec                                         # every node, from its own inputs
uv run python -m larry.run replay build/rec --live mission,planner,obstacle_fusion,emergency_brake
uv run python -m larry.run replay build/rec --live mission,planner,obstacle_fusion,emergency_brake --set nodes.emergency_brake.params.threshold_m=4.0
```

Free-running recording (iceoryx2, four processes), the what-if (brake threshold 5 m → 4 m), shortened. The ticks differ a little from run to run; the replay of each run is exact:

```
replay subgraph mission,planner,obstacle_fusion,emergency_brake live, the rest recorded; config 55f1a0d22d520a01 (what-if; recorded d349922d44bdb73f)
  mission              differs first at k=162 t=16.20s in.brake: recorded [BrakeCommand(... engaged=True, distance_in_meters=4.898)] replayed []
  planner              differs first at k=163 t=16.30s in.mission: recorded [Mission(... phase=CONTROLLED_STOP ...)] replayed [Mission(... phase=DRIVE_TO_TASK ...)]
  obstacle_fusion      bit-for-bit equal
  emergency_brake      differs first at k=161 t=16.10s out.brake: recorded [BrakeCommand(...)] replayed []
```

The change goes one hop per tick: brake output, then mission input, then planner input.
Without `--set`, every node is bit-for-bit equal, and `replay` exits 1 on any divergence.

The same works for `lockstep` and `cosim` recordings. A `cosim` recording holds the same records as the `lockstep` recording of the same config (`tests/test_recording.py`).

## 6 Limits

- **Foxglove.** The file opens (MCAP), with topics, times, and metadata. But Foxglove cannot decode `larry-c` messages: it knows `omgidl` + `cdr`, not C layout. The bytes stay exact for replay. A Foxglove view needs an export, or a second encoding: OQ-23.
- **Real time.** The log time is the tick time on the runner's clock: `ManualClock` (from 0) in lockstep, `CLOCK_MONOTONIC` free-running. No wall time is recorded: OQ-24.
- **The node only.** The recording holds node inputs and outputs, not transport samples. So it shows a lost frame as a missing input; it does not show the loss itself. That is the point (§2), but a transport bug does not show up in a replay.
- **Open questions:** OQ-23 to OQ-28.
