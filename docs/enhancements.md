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

**Now.** Ports support streams and events only. Step 5 checked whether the mission logic needs either: it does not (`mission.md` §9). The state machine's verdicts travel as a stream keyed by command ID, and readers keep the latest value of a stream in their state.

**Trigger.** Many nodes need the same slow-changing value (global config, maps), or a reader must see a value published before it started (late joiner).

### E-11 Service settings in the graph

**Now.** The process that creates an iceoryx2 service fixes its settings (subscriber buffer size, history, overflow). A later process may only *require* up to them. `IoxTransport` opens with what the port needs and creates with `MAX_DEPTH`. So larry nodes work together in any start order. But a foreign program (any iceoryx2 program outside larry) that creates the service first with default settings makes a later larry reader with `depth=3` fail (clear error).

**Proposal.** Declare service settings in the graph (`Stream(Distance, max_depth=..., history=...)`). Every transport creates every service with the same settings, whatever the start order.

**Trigger.** Services need different settings (history for late joiners, larger buffers), or foreign programs share services with larry.

## Timing

### E-04 Brake latency vs lockstep (R-N-02) (decided in step 6)

**Measured.** In lockstep (Jacobi form), each hop adds one tick. With `configs/sim.toml` the sim world raises the alarm at tick $k$, and the brake command is at $k+1$: its stamp is exactly one period $h$ (100 ms) after the sample's (`tests/test_sim.py::test_brake_latency_is_exactly_one_tick`). The cross-process run gives the same trace, so the same latency. The command acts at the fake control unit at $k+2$ and in the sim world at $k+3$; over MAVLink the bridge and the control unit's link side add two ticks. R-N-02 measures only sensor to brake *command*, so these hops do not count against it, but they show up in the stopping distance.

So lockstep does not meet R-N-02 as written: "less than one sensor period".

**Decision.** Keep previous-tick reads on every edge. Propose that R-N-02 reads "at most one sensor period" in lockstep. The requirement is the owner's: `open-questions.md` OQ-17. No code depends on the answer.

**Rationale.**
- One tick per hop makes lockstep deterministic for any graph, cycles included (sim → brake → control unit → sim). It also keeps the cross-process protocol simple: one barrier and one marker per link per tick (`lockstep.md` §6).
- A same-tick edge, sensor → brake (Gauss–Seidel on that edge), needs an ordered sub-step inside the tick: the brake's process must wait for the sensor's tick-$k$ marker before it steps. Then the markers or the runner must know a topological order, and a cycle through that edge becomes an error.
- One tick per hop is the model's upper bound for a hop. Free-running, the brake wakes at most one period after the sample (on average $h/2$), plus the transport (µs on iceoryx2). So the deployed system can meet "less than one period" while the lockstep model reports exactly one. Not measured free-running yet.
- Multi-rate (E-19, brake at $2/h$) meets "less than one period" in lockstep too ($h/2$). It doubles the ticks of every node and needs multi-rate support in the runner.

**Trigger to revisit.** The owner keeps "less than one period" for lockstep (then E-19), or a free-running measurement exceeds one period.

### E-18 Lockstep across processes over ZMQ

**Now.** `cosim` runs the bus on iceoryx2 only, so all mission-unit processes are on one host. The ZMQ transport has end-of-tick markers, but its lockstep reader waits only for writers in its own process, and `ready()` counts only readers in its own process.

**Proposal.** Count writers and readers from the graph (the member knows the whole graph), and use `tcp://` endpoints. Then mission-unit nodes can run on two hosts.

**Trigger.** Mission-unit nodes on two computers, or `open-questions.md` OQ-21.

### E-19 Multi-rate lockstep

**Now.** Every node steps on every tick (`lockstep.md` §4 describes multi-rate).

**Proposal.** A node has period $m_i h$ and steps when $m_i$ divides $k$. Writers send a marker on every base tick, also when their node did not step, so readers never wait for a node that is not due.

**Trigger.** OQ-17 option (b), or a node that must run slower or faster than 10 Hz in sim.

## Messages

### E-12 Message timestamps (done in step 4; two parts deferred)

**Done (step 4).** Every message in `idl/larry.idl` starts with `Header { int64 stamp_ns; }`. `stamp_ns` is the time the data is valid for, on the source's injected clock:
- for a measurement, the time it was sampled;
- for an estimate, the time of the data it came from;
- for a command, the tick time it was issued at.

The emergency brake ignores a `Distance` sample older than `max_age_s` (default 0.25 s, that is 2.5 sensor periods) at its tick time `t`. So a stalled sensor no longer keeps the brake acting on old readings (`tests/test_sim.py`).

**Not in the header, on purpose.**
- *Source tick index.* A step function does not know its tick index $k$. Only the runner does. In lockstep, `stamp_ns` is $t_k$, so $k = (\text{stamp} - t_0)/h$ exactly, because times are integer nanoseconds. Cross-process lockstep needs the tick index on the *link*, next to the end-of-tick marker. Step 6 does this in the transports: ZMQ frames, the iceoryx2 user header, and `LARRY_TICK` on MAVLink (`lockstep.md` §6, `bridges.md` §6).
- *Sequence number.* A per-writer counter would detect drops and duplicates. But every publishing node would have to count in its state. MAVLink already has a per-link sequence number. **Trigger:** a reader must tell "lost" from "not sent" on an iceoryx2 stream.

**Deferred: clocks across computers (E-13).** `stamp_ns` compares correctly across processes on one host, where every free-running process uses `CLOCK_MONOTONIC`. Across computers it does not.

### E-13 Clock alignment across computers

**Now.** Header stamps from the control unit or the operator are on *their* clocks. The MAVLink bridges map `time_boot_ms` to MU time with an offset of zero and undo the uint32 wrap against the receiver's `t` (`larry.mavlink.codec.from_ms`). That is correct only on one host (the demo) and in lockstep, where there is one sim clock.

**Proposal.** MAVLink `TIMESYNC` on each link. The bridge keeps an offset estimate and maps remote stamps into MU time. Log the offset (`to-toss.md` §4).

In lockstep across processes (step 6) the offset is exactly zero: every process uses the runner's tick time $t_k$.

**Trigger.** The MU and the control unit run on different computers.

### E-07 `Position` and `State` precision

They use `c_float` (32-bit). The goal `123.456` arrives as `123.45600128…`. Decide in the IDL step (step 3) whether to use `c_double`.

## Tooling

### E-08 Install the `iox2` CLI (decided in step 7)

`cargo install iceoryx2-cli --version 0.10.1` (match the Python package version). Installed and evaluated in step 7 (`recording.md` §2).

**Decision.** Use it to inspect a live system: `iox2 service list`, `service details` (type name, size, alignment, nodes), `service hz`. Do not use `iox2 service record/replay` for Larry: it records one pub-sub service as its writer published it, with millisecond times. It records no events, no other transport, and not what a node read at a tick. Recording is `larry.recording` (MCAP, from the runner's tick records).

### E-09 Stub generator: re-verify after upgrades

The return-type tables in `scripts/gen_iceoryx2_stubs.py` were verified at runtime on iceoryx2 0.10.1. `tests/test_stubs_fresh.py` detects drift but does not verify the tables. Re-probe them when iceoryx2 changes version.

## Integration

### E-10 Connect to talos

Candidates: a Rust or C++ node (cross-language payloads via the IDL), or a talos lab that uses this repo.

**Trigger.** The IDL generator (step 3) can emit a second language.

## Bridges and fakes (found in step 4)

### E-14 Operator acks carry the state machine's verdict (done in step 5)

The state machine answers each command on `command_verdicts` (a stream keyed by command ID). The operator bridge acks with that verdict: ACCEPTED, DENIED, or TEMPORARILY_REJECTED (`mission.md` §3, `larry.mavlink.reliable.Replies`).

### E-15 Command order on the lossy link (proposal implemented in step 5)

Commands arrive at most once, but not in order. The state machine judges each on its own merits. LEAVE_BASE before START_UP gets TEMPORARILY_REJECTED, and the operator's retry is judged again (`mission.md` §3). The owner's decision is open: `open-questions.md` OQ-02.

### E-16 Fake control unit: clearing a controlled stop

**Now.** On MU heartbeat loss the fake control unit makes a controlled stop and latches it forever (`fakes.nodes.cu_link`). `about-larry.md` §2 says that the operator clears the fault. That message has no path to the control unit yet.

**Proposal.** The MU forwards `LARRY_CMD_CLEAR_FAULT` (acked) to the control unit once its own heartbeat is back.

**Now (step 5).** The state machine denies CLEAR_FAULT; a run ends in CONTROLLED_STOP (`open-questions.md` OQ-07).

**Trigger.** A scenario that continues after a fault.

### E-17 Link service checks in the graph

**Now.** A UDP link service must have exactly one reader process (it binds the address) and one writer. The graph checks one writer per service. A second reader of a link fails at startup with "address in use". In lockstep the bus allows several readers, so the mistake only shows up free-running.

**Proposal.** `Graph` rejects a link service with more than one reader.

**Trigger.** A config wires a link to two readers.
