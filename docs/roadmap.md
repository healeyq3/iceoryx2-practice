# Roadmap

Deferred work with no fixed step: `enhancements.md`. The current design: `architecture.md`.

| Step | Work | Status |
|---|---|---|
| 0 | Tutorial programs run. Package layout. iceoryx2 stubs. | done |
| 1 | Clocks (`larry.clock`): injected time, shutdown. | done |
| 2 | Ports and transports (in-memory, iceoryx2). | done; redone in E1–E2 |
| 3a | Message IDL: OMG IDL subset; generate `messages.py` (typed fields). MAVLink XML for the bridges. | done (`docs/idl.md`) |
| 3b | Graph spec: nodes declare ports; the graph wires them to services and checks the system. | done |
| 3c | Configuration: TOML base + overlays, node registry, check → artifact → run. | done (`docs/config.md`) |
| 4–8 | First pass (tag `first-pass`): outside world, mission logic, lockstep across processes, recording, replay. Not merged; replaced by E1–E4. | learned from (`lessons-learned.md`) |
| E1 | Event-driven core: four port kinds, triggers, `Schedule`, runners, the conductor (waves). | done |
| E2 | iceoryx2 for all kinds, real-time loop, launcher (one process per node), sim across processes. | done |
| E3 | The real nodes and the fakes; scenarios. | done |
| E4 | Recording and replay per node; what-if. | done |
| E5 | Timer lag in real time: periodic nodes run up to ~5 ms late on macOS (WaitSet timeout granularity?). Measure, then fix or bound it. | next |
| E6 | UDP link adapter: an edge process between the `external` link services and UDP. The bridges do not change. | |
| E7 | Interactive operator CLI over the UDP adapter (reuses `fakes.operator.step`). Needs E6. | |
| E8 | Fault clearing (CLEAR_FAULT, E-16): operator → mission → control unit; the brake and the controlled stop stop latching for good. | |
| E9 | Sensor readers and processors: ultrasonic echo → Distance, lidar scan → nearest obstacle; an option for the sim world to send raw data, so the processors run in sim too. | |
| E10 | Liveness as an Event (design note D1): iceoryx2's `notifier_dead_event` reaches the brake as an Event input; a fault-injection node tests it in sim. | |
| E11 | Cross-computer sim (OQ-21): the conductor's pipe protocol over a network socket. Only with a second machine. | later |

The open items behind E5–E11 are explained in `architecture.md` §8.
