# Branch `event-driven`: plan and status

Working notes for this branch (kept current; read `docs/architecture.md` for the design).

## Rules (from the owner, 2026-11-28)
- Logical time is t only. A write stamped t triggers its readers at the same t.
  The runner orders an instant in waves. No δ, no microsteps in the node API.
- One node per process. The in-process sim (LocalRunner + memory bus) is a test harness only.
- Typing enforced: `uv run basedpyright` reports 0 errors and 0 warnings (tests/test_types.py).
- Build all the real nodes of docs/about-larry.md.
- No hacks: if an abstraction does not fit, change the abstraction.

## Steps
1. [x] Core semantics in memory: ports, triggers + Schedule, node, graph, config, memory transport, NodeRunner, conductor (LocalRunner). Tests.
2. [x] iceoryx2 transport (4 kinds), real-time loop (WaitSet), launcher (services first, one process per node), RemoteRunner. Test: cross-process sim == in-process sim.
3. [x] IDL + MAVLink + real nodes (brake, fusion, battery monitor, mission, planner, trajectory, cu_bridge, operator_bridge) + fakes (sim world, control unit, operator, link). Full-mission scenario test.
4. [x] Recording and replay.
5. [x] Docs: architecture.md (pickup guide), lockstep.md (waves), lessons-learned, design note banner.
