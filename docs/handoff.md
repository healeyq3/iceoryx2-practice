# Handoff: fixing the 2026-11-28 review

Written 2026-11-28 for the next session. Pick up here.

## 1 Where things are

- `main` = `origin/main`: the code is as of `8e36656` ("Layout: one directory per layer; one `larry` command"); the next commit adds only `docs/review-2026-11-28.md` and this file.
- Checks at that commit: `uv run pytest -q` 175 passed (about 20 s); `uv run basedpyright` 0 errors, 0 warnings (strict, also enforced by `tests/test_types.py`).
- Tags: `tick-model` (the old fixed-tick main), `first-pass` (the first pass at steps 4–8; `docs/lessons-learned.md` cites it).
- The branch `step-4-outside-world` still exists locally and on GitHub; its tip is `first-pass`. Deleting it was blocked by a permission check; the owner can run `git branch -D step-4-outside-world && git push origin --delete step-4-outside-world`.
- The review found 14 bugs (B1–B14) and 10 simplifications (S1–S10): `docs/review-2026-11-28.md`. The docstring pass (2026-11-29) added B15–B20 and owner questions Q1–Q6 there. Nothing is fixed yet.
- Every public class and function now has a docstring (2026-11-29); read them with the code.

## 2 Read first

1. `docs/architecture.md`: the model, the layout by layer, every decision and why.
2. `docs/review-2026-11-28.md`: each finding with its location, scenario and suggested fix.
3. `docs/lockstep.md` §5–7 (semantics), `docs/mission.md` (mission logic), `docs/bridges.md` (MAVLink).
4. `docs/lessons-learned.md` §9 (working with agents) and §10.

## 3 Owner decisions needed before the work that depends on them

| Decision | Options | Recommendation | Blocks |
|---|---|---|---|
| B6: how a peer detects a restarted sender | (a) key commands on (sender, command, id); (b) a session ID that resets the peer's inbox | (b): it also covers the same command re-sent under a reused ID | WS-B, B6 only |
| B2: the bound on requests in flight | (a) per port: `RequestOut(..., max_in_flight=8)`; (b) one global constant | (a): explicit where it matters, sized per service | WS-B, B2 only |
| `about-larry.md` R-N-03 cites `to-toss.md`, which is outside the repo | replace with `architecture.md` §1, or keep | replace | nothing |

## 4 Rules for every agent (from the owner)

- No hacks. If an abstraction does not fit, change the abstraction, or stop and report. A brief's preference is not a reason to work around the design (`lessons-learned.md` §1, §9).
- Keep the design's invariants: one node per process; the conductor owns time and never sees data; nodes are deterministic and keep their own state (params in a frozen `Params` dataclass at `self.params`; state is `init=False` fields; `Instance.make()` gives each run its own node); the receiver declares triggers; zero logical delay with waves; no arbitrary model parameters (justify every number physically).
- Strict typing stays clean (0 errors, 0 warnings). The abstract/final pattern (`src/larry/core/abstract.py`): no `hasattr`, no `super().__init__`, `@final` + `__slots__` on concrete classes.
- No shims and no re-exports: every import names its module.
- Each bug fix starts with a regression test that fails, then the fix. Name the test after the behaviour, and cite the finding id (B1, ...) in the commit message, not in the test name.
- Commit work in progress often, one commit per finding or per small group, with the attribution line. Do not push; the main session merges and pushes.
- Docs: short sentences, ASD-STE100 style; update the doc that describes the behaviour you change (architecture, mission, bridges, lockstep).
- Verify claims before reporting them (run the command; quote the output).

## 5 Workstreams

Each workstream runs in its own git worktree (`isolation: "worktree"`), so agents never edit one checkout at the same time. The file lists say who owns what; a workstream that must touch another's file stops and reports instead.

Phase 1 runs WS-A, WS-B and WS-C in parallel. Phase 2 (WS-D) starts after all three are merged, because it refactors the files they fix.

### WS-A Semantics and safety (B1, B4, B5, B10, B11, and the duplicate-Deadline item of B14)

- **Owns:** `src/larry/core/triggers.py`, `src/larry/nodes/safety/`, `src/larry/nodes/perception/`, `src/larry/nodes/mission/`, `tests/test_triggers.py`, `tests/test_nodes.py`, `tests/test_scenarios.py`, `docs/mission.md`, `docs/lockstep.md`.
- **Work:**
  - B1: a deadline that is overdue when a write is seen still fires (`Missed` at its due time, then re-arm). Test with the repro in the review.
  - B4: the obstacle picture goes to NaN at its deadline.
  - B5: a non-finite sample is a sensor fault (the brake engages); fusion ignores non-finite readings. Do not touch `config.py`: WS-B does the non-finite params.
  - B10: TASK is "newest wins" by command ID.
  - B11: when braked, deny every command except CLEAR_FAULT.
  - B14: `Schedule.of` rejects two Deadlines on one port.
- **Done when:** each item has a failing-then-passing test; the scenarios still pass; the docs say what changed.

### WS-B Untrusted input and limits (B2, B3, B6, B12)

- **Owns:** `src/larry/mavlink/`, `src/larry/nodes/bridges/`, `src/fakes/`, `src/larry/core/ports.py` (only if B2 decision (a)), `src/larry/system/config.py`, the `IoxServices` class in `src/larry/runtime/transports/iox.py` (not the waiter), the request bound check in `src/larry/runtime/runner.py` (`_sends` only), `tests/test_mavlink.py`, `tests/test_config.py`, `tests/test_iox.py`, `docs/bridges.md`, `docs/config.md`.
- **Work:**
  - B3: one `_as_int(x, lo, hi) -> int | None` for every float-to-int of MAVLink params; non-finite or out-of-range values make an invalid command (ack DENIED); check TASK targets are finite. Test with NaN, inf and 2^40 params at both bridges and the fake CU.
  - B2: the bound on requests in flight (per the decision), sized in `IoxServices`, enforced by the runner on both transports; the operator bridge caps the requests it creates per step and answers the rest TEMPORARILY_REJECTED. Test: more than 4 requests in one step on memory and iox.
  - B6: restart detection (per the decision), on both links.
  - B12: wrap `ValueError` from node construction as `ConfigError` with the location; reject non-finite float params.
- **Done when:** a fuzz-style test of the bridges with random valid frames (random params, including NaN/inf) never raises.

### WS-C Process lifecycle (B7, B8, B9, B13, stale iceoryx2 resources and truncated recordings from B14, and S8)

- **Owns:** `src/larry/runtime/remote.py`, `launch.py`, `proc.py`, `realtime.py`, the waiter (`IoxWaiter`, `IoxTransport.waiter`) in `src/larry/runtime/transports/iox.py`, `src/larry/record/recording.py` (truncated last line only), `src/larry/core/clock.py` (only if needed for the lifeline), `tests/test_launch.py`, `tests/test_replay.py`, `docs/architecture.md` §4.
- **Work:**
  - B7: close every runner even if one fails; no `BrokenPipeError` escapes `close()`; the first real error is what the user sees.
  - B8: a lifeline pipe per real-time child, attached to its WaitSet with the shutdown fd; handlers installed before spawning; `try/finally` around spawn/wait/stop; non-zero exit when a node failed.
  - B9: timeouts on every conductor read and on the stop handshake; then terminate, then kill.
  - B13: sim children ignore SIGINT (the conductor owns them).
  - S8: one `spawn`/`reap` pair, used by sim and real time.
  - B14: remove dead iceoryx2 nodes at launcher start; a recording with a partial last line still reads (and says so).
- **Tests to add:**
  - a remote node raises: the launcher reports that error, exits non-zero, and no child is left running;
  - SIGKILL the real-time launcher: every node exits within 2 s;
  - a node that hangs in `step`: the sim fails with a timeout error naming it.
- **Done when:** those tests pass on macOS, and `pgrep -f larry` is empty after the full suite.

### WS-D Simplifications (phase 2: S1–S7, S9, S10)

- **Starts after** WS-A, WS-B and WS-C are merged into main. S8 is done in WS-C.
- **Work:** apply the simplifications in the review's order. S1, S2, S3, S6 and S7 were already shown green on a scratch copy (the reviewer's notes are in the review). Each one is its own commit; behaviour must not change (the equality tests and the replay tests are the guard).
- **Done when:** about 150 fewer lines in `src`, all tests green, typing clean, and `docs/architecture.md` §5 updated if a module's role changed.

## 6 How the main session merges

1. Wait for a workstream's report; read its diff (`git diff main...<branch>`), not just its summary.
2. Run `uv run pytest -q` and `uv run basedpyright` on the branch; reproduce one or two of its claims.
3. Merge (fast-forward or a merge commit), then rerun the checks on main before the next workstream merges.
4. Update `docs/review-2026-11-28.md`: mark each finding fixed, with the commit.
5. Push only when the owner says so.

## 7 After the review

The roadmap continues at step 13 (`docs/roadmap.md`): timer lag in real time, the UDP link adapter, the interactive operator, fault clearing, sensor processors, liveness as an Event, and the cross-computer sim.
