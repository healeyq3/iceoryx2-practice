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

**Options.**
- Run the brake at a higher rate than the sensor (multi-rate, `lockstep.md` §4).
- Allow same-tick reads on selected edges (Gauss–Seidel on an acyclic subgraph).
- Relax R-N-02.

**Trigger.** Step 5 (cross-process lockstep) design.

## Messages

### E-12 Message timestamps (incomplete)

**Now.** Messages carry no timestamps. A reader cannot tell a fresh sample from a stale one. Example: if the sensor stalls, the brake keeps acting on its last readings and does not know their age.

**Proposal.** A shared `Header` struct in `idl/larry.idl` (sample time, and later the source tick index), included in every message. Nodes then use `t` to reject stale inputs. Replay (step 8) and the clock alignment in `to-toss.md` also need source timestamps.

**Trigger.** Step 4: the sim world is the first source of sample times.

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
