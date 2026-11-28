# Future enhancements

Work that we deferred on purpose. Each item states the trigger: the condition that makes the work worth doing.

## Messaging

### E-01 Zero-copy ports (opt-in)

**Now.** Readers get owned copies. Writers use `send_copy`. So the iceoryx2 transport copies once per write and once per reader (`larry/transports/iox.py`). Samples still go through shared memory, and nothing is serialized.

**Cost (measured, iceoryx2 Ipc, 2026-11-28).**

| Payload | Read as view | Read as copy | `send_copy` |
|---|---|---|---|
| 16 B (`Distance`) | 0.51 µs | 0.60 µs | 0.93 µs |
| 1 MB | 0.69 µs | 16.06 µs | 12.72 µs |

A view costs the same for any size. A copy costs time proportional to size × readers.

**Proposal.**
- Read side: `StreamIn(..., borrow=True)`. The node gets views into shared memory. A view is valid only during `step`. The runner holds the samples during `step` and then releases them. A node that keeps a value in its state must copy it. A debug mode can wrap views and invalidate them after the tick.
- Write side: a loaned buffer that the node fills. This conflicts with "`step` returns its outputs as values", so it needs a design decision.
- The in-memory and ZMQ transports must give the same semantics (views of their own buffers).

**Trigger.** A node has a large payload (camera frame, point cloud), or many readers on one large stream.

### E-02 ZMQ: more than one writer per service

**Now.** One writer per service (one `bind` per endpoint). `Network.claim` rejects a second writer.

**Options.** An XSUB/XPUB proxy (broker), or one endpoint per writer plus a registry for discovery.

**Trigger.** A service needs two producers on the ZMQ transport.

### E-03 Request-response and shared-state (blackboard) ports

**Now.** Ports support streams and events only.

**Trigger.** A node needs the autopilot pattern (iceoryx2 book: request-response page) or the global config (blackboard page).

### E-11 Service settings in the graph

**Now.** The process that creates an iceoryx2 service fixes its settings (subscriber buffer size, history, overflow). A later process may only *require* up to them. `IoxTransport` opens with what the port needs and creates with `MAX_DEPTH`. So larry nodes work together in any start order. But a foreign program (any iceoryx2 program outside larry) that creates the service first with default settings makes a later larry reader with `depth=3` fail (clear error).

**Proposal.** Declare service settings in the graph (`Stream(Distance, max_depth=..., history=...)`). Every transport creates every service with the same settings, whatever the start order.

**Trigger.** Services need different settings (history for late joiners, larger buffers), or foreign programs share services with larry.

## Timing

### E-04 Brake latency vs lockstep (R-N-02)

**Now.** In lockstep (Jacobi form), each hop adds one tick. The sensor signals at tick $k$ and the brake acts at tick $k+1$: one full sensor period. R-N-02 requires *less* than one period.

In sim the brake reaches the vehicle later still. With `configs/sim.toml`, the brake command acts at the fake control unit at $k+2$ and in the sim world at $k+3$. Over MAVLink (`configs/sim_mavlink.toml`), the bridge and the control unit's link side add two more ticks. R-N-02 measures only sensor to brake *command*, so these hops do not count against it, but they show up in the stopping distance.

**Options.**
- Run the brake at a higher rate than the sensor (multi-rate, `lockstep.md` §4).
- Allow same-tick reads on selected edges (Gauss–Seidel on an acyclic subgraph).
- Relax R-N-02.

**Trigger.** Step 5 (cross-process lockstep) design.

## Messages

### E-12 Message timestamps (done in step 4; two parts deferred)

**Done (step 4).** Every message in `idl/larry.idl` starts with `Header { int64 stamp_ns; }`. `stamp_ns` is the time the data is valid for, on the source's injected clock:
- for a measurement, the time it was sampled;
- for an estimate, the time of the data it came from;
- for a command, the tick time it was issued at.

The emergency brake ignores a `Distance` sample older than `max_age_s` (default 0.25 s, that is 2.5 sensor periods) at its tick time `t`. So a stalled sensor no longer keeps the brake acting on old readings (`tests/test_sim.py`).

**Not in the header, on purpose.**
- *Source tick index.* A step function does not know its tick index $k$. Only the runner does. In lockstep, `stamp_ns` is $t_k$, so $k = (\text{stamp} - t_0)/h$ exactly, because times are integer nanoseconds. Cross-process lockstep (step 6) needs the tick index on the *link*, next to the end-of-tick marker. The ZMQ transport already works this way. See `bridges.md` §6 for MAVLink.
- *Sequence number.* A per-writer counter would detect drops and duplicates. But every publishing node would have to count in its state. MAVLink already has a per-link sequence number. **Trigger:** a reader must tell "lost" from "not sent" on an iceoryx2 stream.

**Deferred: clocks across computers (E-13).** `stamp_ns` compares correctly across processes on one host, where every free-running process uses `CLOCK_MONOTONIC`. Across computers it does not.

### E-13 Clock alignment across computers

**Now.** Header stamps from the control unit or the operator are on *their* clocks. The MAVLink bridges map `time_boot_ms` to MU time with an offset of zero and undo the uint32 wrap against the receiver's `t` (`larry.mavlink.codec.from_ms`). That is correct only on one host (the demo) and in lockstep, where there is one sim clock.

**Proposal.** MAVLink `TIMESYNC` on each link. The bridge keeps an offset estimate and maps remote stamps into MU time. Log the offset (`to-toss.md` §4).

**Trigger.** The MU and the control unit run on different computers.

### E-07 `Position` and `State` precision

They use `c_float` (32-bit). The goal `123.456` arrives as `123.45600128…`. Decide in the IDL step (step 3) whether to use `c_double`.

## Tooling

### E-08 Install the `iox2` CLI

`cargo install iceoryx2-cli --version 0.10.1` (match the Python package version). Useful for `iox2 service list/details`, and to evaluate `iox2 service record/replay` (step 6).

### E-09 Stub generator: re-verify after upgrades

The return-type tables in `scripts/gen_iceoryx2_stubs.py` were verified at runtime on iceoryx2 0.10.1. `tests/test_stubs_fresh.py` detects drift but does not verify the tables. Re-probe them when iceoryx2 changes version.

## Integration

### E-10 Connect to talos

Candidates: a Rust or C++ node (cross-language payloads via the IDL), or a talos lab that uses this repo.

**Trigger.** The IDL generator (step 3) can emit a second language.

## Bridges and fakes (found in step 4)

### E-14 Operator acks mean "received", not "accepted by the state machine"

**Now.** The operator bridge acknowledges every known command with `MAV_RESULT_ACCEPTED` as soon as it arrives, and puts it on `operator_commands` once (`docs/bridges.md` §4). Nothing reads that service yet.

**Proposal.** The state machine (step 5) answers each command. The bridge then acks with its verdict: DENIED in the wrong phase, TEMPORARILY_REJECTED while busy. This needs a reply path from the state machine to the bridge, either a stream keyed by command ID or request-response (E-03).

**Trigger.** Step 5.

### E-15 Command order on the lossy link

**Now.** Commands arrive at most once, but not in order: under loss, a retry of command 2 can land after command 3 (`tests/test_mavlink.py`).

**Options.** Have the bridge release commands in ID order, holding back a gap until it fills. Or let the state machine judge each command on its own merits; `task` then `leave_base` works in either order. The second option is simpler and fits a lossy link.

**Trigger.** Step 5, when the state machine consumes commands.

### E-16 Fake control unit: clearing a controlled stop

**Now.** On MU heartbeat loss the fake control unit makes a controlled stop and latches it forever (`fakes.nodes.cu_link`). `about-larry.md` §2 says that the operator clears the fault. That message has no path to the control unit yet.

**Proposal.** The MU forwards `LARRY_CMD_CLEAR_FAULT` (acked) to the control unit once its own heartbeat is back.

**Trigger.** Step 5 (phases and authority handover).

### E-17 Link service checks in the graph

**Now.** A UDP link service must have exactly one reader process (it binds the address) and one writer. The graph checks one writer per service. A second reader of a link fails at startup with "address in use". In lockstep the bus allows several readers, so the mistake only shows up free-running.

**Proposal.** `Graph` rejects a link service with more than one reader.

**Trigger.** A config wires a link to two readers.
