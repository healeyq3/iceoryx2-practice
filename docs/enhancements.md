# Future enhancements

Work that we deferred on purpose. Each item states the trigger: the condition that makes the work worth doing.
Planned work with an order is in `roadmap.md`.

## Messaging

### E-01 Zero-copy ports (opt-in)

**Now.** Readers get owned copies. Writers use `send_copy`. So the iceoryx2 transport copies once per write and once per reader (`larry/runtime/transports/iox.py`). Samples still go through shared memory, and nothing is serialized.

**Cost (measured, iceoryx2 Ipc, 2026-11-28).**

| Payload | Read as view | Read as copy | `send_copy` |
|---|---|---|---|
| 16 B (`Distance`) | 0.51 µs | 0.60 µs | 0.93 µs |
| 1 MB | 0.69 µs | 16.06 µs | 12.72 µs |

A view costs the same for any size. A copy costs time proportional to size × readers.

**Proposal.**
- Read side: `StreamIn(..., borrow=True)`. The node gets views into shared memory. A view is valid only during `step`. The runner holds the samples during `step` and then releases them. A node that keeps a value in its state must copy it. A debug mode can wrap views and invalidate them after the step.
- Write side: a loaned buffer that the node fills. This conflicts with "`step` returns its outputs as values", so it needs a design decision.
- Recording and replay copy anyway (`larry.record.recording`).
- The memory transport must give the same semantics (views of its own buffers).

**Trigger.** A node has a large payload (camera frame, point cloud), or many readers on one large stream.

## Timing

### E-13 Clock alignment across computers

**Now.** Stamps cross the MAVLink links as `time_boot_ms`, and the receiver undoes the uint32 wrap with its own clock (`larry.mavlink.codec.from_ms`). That assumes one clock: one host computer, or sim time.

**Proposal.** MAVLink TIMESYNC on both links; each bridge keeps the offset and converts stamps.

**Trigger.** The mission unit and a peer run on different computers with real clocks.

## Messages

### E-07 `float` precision in messages

`VehicleState`, `Guidance`, `Path` and `Mission.goal` use `float` (32-bit): a goal of `123.456` arrives as `123.45600128…`. MAVLink uses `float` for the same fields. Use `double` inside the mission unit only if a node needs it.

**Trigger.** A position error of about 10 µm at 100 m matters (it does not for Larry).

## Tooling

### E-08 Install the `iox2` CLI

`cargo install iceoryx2-cli --version 0.10.1` (match the Python package version). Useful for `iox2 service list/details` while a system runs. Its recorder (`iox2 service record`) records only what writers published (no events, no timing), so Larry records per node instead (`larry.record.recording`).

### E-09 Stub generator: re-verify after upgrades

The return-type tables in `scripts/gen_iceoryx2_stubs.py` were verified at runtime on iceoryx2 0.10.1. `tests/test_stubs_fresh.py` detects drift but does not verify the tables. Re-probe them when iceoryx2 changes version.

## Integration

### E-10 Connect to talos

Candidates: a Rust or C++ node (cross-language payloads via the IDL), or a talos lab that uses this repo.

**Trigger.** The IDL generator can emit a second language.

## Done

| Item | Resolved by |
|---|---|
| E-02 ZMQ: more than one writer per service | ZeroMQ transport removed (one transport: iceoryx2) |
| E-03 Request-response and shared-state ports | `RequestIn`/`ReplyOut`, `StateIn`/`StateOut` (`larry.core.ports`) |
| E-04 Brake latency vs lockstep (R-N-02) | zero logical delay with waves (`lockstep.md` §5; `tests/test_scenarios.py::test_the_brake_reacts_at_the_samples_own_time`) |
| E-11 Service settings in the graph | `IoxServices` creates every service, sized from the graph, before any node starts |
| E-12 Message timestamps | `Header` in every message (`idl/larry.idl`) |
