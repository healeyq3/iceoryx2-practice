# Lessons learned: the `step-4-outside-world` branch

The branch `step-4-outside-world` (pushed, not merged; last commit `2b63f1b`) implements roadmap steps 4 to 8 on top of `main` at `046ac7b`. Subagents implemented it fast, to find the failure points of the `main` architecture. This document lists what the branch taught us. It is input for the redesign on `main`, not a description of `main`.

Branch references: `docs/open-questions.md` (OQ-nn), `docs/mission.md`, `docs/bridges.md`, `docs/recording.md`, `docs/lockstep.md` §6.

**Where that work lives.** Tag `first-pass` (= `2b63f1b`, the branch's last commit) keeps it reachable even if the branch is deleted. The fixed-tick `main` it started from is tag `tick-model` (`d999646`). To read a file from it:

```sh
git show first-pass:docs/open-questions.md      # the OQ-nn list cited below
git show first-pass:src/larry/nodes/mission.py
git diff tick-model first-pass --stat            # everything the first pass changed
```

§10 is about the branch that replaced the tick model (`event-driven`, now `main`).

## 1 Port model: two port kinds are not enough

`main` has two port kinds: a stream (ordered messages, depth, drop-oldest) and an event (enum id, no payload, "happened at least once this tick"). Step 5 needed more, and the branch emulated the missing kinds with streams. Those emulations are hacks.

| Need on the branch | What the branch did | Correct abstraction |
|---|---|---|
| Mission state, vehicle state, obstacle picture, the requested maneuver: values that hold until they change | Writer publishes every tick. Every reader keeps "latest value" in its own state (`mission.md` §9). | A **state / latest-value port** (iceoryx2 blackboard). One owner writes; readers read the current value; a late joiner sees it. |
| A phase change, with old and new phase | `PhaseChange` as a sparse stream, because an event has no payload. Net change per tick only (OQ-14). | An **event with a payload**, or derive changes from the state port. Decide which. |
| Operator command → verdict; MU "take over" → CU "done" | Commands and verdicts as two streams keyed by command ID. The handover is a latest-value request + status echo (OQ-04). | **Request–response** with an explicit correlation, or confirm that a stream pair is the model. |
| A late-starting process must see current values | Republish every tick | Latest-value port semantics |

Lessons:
- The brief for step 5 said "prefer not adding a new port kind". That pushed the implementer to the stream emulations. Decide the port kinds from the data semantics first. Do not optimise for the number of port kinds.
- A missing port kind spreads into every node that needs it: each reader gets its own "keep the last value" code, and its own staleness rule.
- Every new port kind must work on every transport, in lockstep, and in recording/replay. That cost is real, but it is paid once. The hack is paid in every node.

## 2 Execution model: every node is time-triggered

All runners call `step` once per period. Nothing runs on arrival.
- Each hop costs one period. In lockstep the sensor → brake path is exactly one period (100 ms) and fails R-N-02 as written (E-04, OQ-17).
- The planner and the trajectory were merged into one node to avoid one extra tick of delay (OQ-09). Latency must not decide the node decomposition.
- The brake reads the raw ultrasonic, not the fused picture, to save one hop (OQ-10). Same problem.
- Multi-rate (E-19) and event-triggered nodes have no place in the model.

## 3 Lockstep across processes

- A barrier from the runner alone is not sufficient. A fast writer can deliver tick-k data before a slow reader reads tick k−1. Each link also needs an end-of-tick marker (`lockstep.md` §6). Keep both.
- iceoryx2 events carry no data, so they cannot carry a tick tag. In lockstep the branch turned every event into a pub-sub service and put the tick in a user header. So lockstep services and free-running services have two different layouts (OQ-20). Lesson: the mapping from a port kind to iceoryx2 must be designed for both modes from the start.
- The MAVLink link needed a new marker message (`LARRY_TICK`) and one stamp per tick (OQ-22).
- Which nodes share a process is only on the command line (`--group`). The config does not say where a node runs (OQ-19). It must, if the graph checks are to cover links between computers.
- Cross-computer lockstep does not work yet (OQ-21): sensor services cross the boundary through iceoryx2, traces are written to the runner's local paths, and link addresses are fixed.

## 4 Reads inside one process are not a snapshot

In a free-running `group` process, the nodes read their inputs one after another. Two readers of one service can get different samples in the same tick. The first replay design failed on 3 of 8 runs because of this. The fix was in replay. The root cause is in the runner: a group has no consistent read phase.

## 5 Bridges and MAVLink

- Good: bridges are pure nodes. Raw frames travel as an IDL message (`MavlinkFrame`), and transports do the I/O (`bridges.md` §2). So the full three-computer system, packet loss included, runs deterministically in one process. Keep this.
- Command IDs that restart at 1 break "newest wins" after a restart (OQ-13). Reliable links need a session ID.
- Reordered commands: judging each command on its merits, with TEMPORARILY_REJECTED → retry, avoids a reorder buffer (OQ-02). This is a protocol decision. It must not depend on which port kinds exist.

## 6 Recording and replay

- Record at the runner (what each node read and wrote per tick), not at the transport. `iox2 service record` records only what a writer published: no events, no drops, no arrival timing (`recording.md` §2). This held up well.
- Replay of one node is pure and exact for every mode, free-running included.
- A latest-value port changes what "the inputs of a tick" means: replay must record the value that was read, not only messages. Design this together with §1.
- Node order changed the trace digest (OQ-28). The identity of a run must not depend on the order of nodes in a file.

## 7 Configuration

- The overlay test applied every overlay combination in file-name order, so overlay names had to sort correctly. The branch added `[overlay] requires` (OQ-03).
- An overlay that changes a node's `kind` keeps the instance name, so the sim world is still called `ultrasonic_sensor` (OQ-11). Replacing a node and renaming it must be separate operations.

## 8 Typing and tests

- ctypes message fields are `Any` to the type checker. Warnings rose from 421 to 1138 over the branch (OQ-12). The IDL generator should emit field annotations.
- `CheckInitMeta.__call__` returned `Any`, which hid node types; fixing it removed about 190 warnings.
- `test_monotonic_periodic_does_not_drift` fails on a loaded host (OQ-16). Wall-clock tests need bounds that test the property (no drift), not a fixed jitter.

## 9 Process (working with subagents)

- An agent that was stopped mid-task left uncommitted, broken work (a `--record` flag read but never declared). Agents must commit work in progress often.
- Agent reports were mostly accurate, but one reported tick number did not match a rerun (192 vs 205). Verify claims before relying on them.
- A brief's preferences become the design. State constraints, not preferred shortcuts (§1).

## 10 The event-driven branch (`event-driven`)

- **No arbitrary parameters.** A first model added a logical delay δ per hop to order the steps inside an instant. It was rejected: nothing physical justifies a δ. Ordering is the runner's job (waves); only links have a real delay, and a link-model node carries it.
- **One node per process removes a class of bugs.** There is one runtime per node. The in-process sim is kept only as a test harness, and a test checks that it gives the same records as the 15-process sim.
- **Canonical text needs sorted sets.** `repr(frozenset)` order depends on string hashing, which changes per process. The first cross-process comparison failed on that alone (`Activation.__repr__` sorts its causes).
- **iceoryx2 defaults are small.** A subscriber buffer holds 2 samples and a service a few nodes. Creating every service from the graph, sized from it, turned silent drops into startup errors.
- **iceoryx2 builders are consumed.** Calling a setter on a builder that was already used panics in Rust. Always chain.
- **A complete base config needs `external` services.** On the vehicle, drivers write the sensor and link services. Marking them is better than weakening the "every read service has a writer" check.
- **Typed fields at the source.** The IDL generator now declares each field's type, so strict typing is clean without casts in the nodes (§8).
