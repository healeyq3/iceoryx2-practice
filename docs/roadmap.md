# Roadmap

Deferred work with no fixed step: `enhancements.md`. The current design: `architecture.md`.

| Step | Work | Status |
|---|---|---|
| 0 | Tutorial programs run. Package layout. iceoryx2 stubs. | done |
| 1 | Clocks (`larry.core.clock`): injected time, shutdown. | done |
| 2 | Ports and transports (in-memory, iceoryx2). | done; redone in steps 9–10 |
| 3a | Message IDL: OMG IDL subset; generate `messages.py` (typed fields). MAVLink XML for the bridges. | done (`docs/idl.md`) |
| 3b | Graph spec: nodes declare ports; the graph wires them to services and checks the system. | done |
| 3c | Configuration: TOML base + overlays, node registry, check → artifact → run. | done (`docs/config.md`) |
| 4–8 | First pass (tag `first-pass`): outside world, mission logic, lockstep across processes, recording, replay. Not merged; replaced by steps 9–12. | learned from (`lessons-learned.md`) |
| 9 | Event-driven core: four port kinds, triggers, `Schedule`, runners, the conductor (waves). | done |
| 10 | iceoryx2 for all kinds, real-time loop, launcher (one process per node), sim across processes. | done |
| 11 | The real nodes and the fakes; scenarios. | done |
| 12 | Recording and replay per node; what-if. | done |
| 13 | Timer lag in real time. Cause: macOS timer coalescing (every wait primitive returns late by a leeway that grows with the timeout, up to about 5 ms), not iceoryx2. Bounded: each real-time node thread asks for latency tier 0 (`larry.runtime.latency`); worst lag in a 10 s run went from 5.9 ms to 1.2 ms. Below that needs the Mach real-time policy (about 0.07 ms), which needs a CPU budget per node: an owner decision. | done (bounded) |
| 14 | UDP link adapter: one process per `[links.X]` between a link's frame streams and a UDP socket (`runtime/udp.py`). The bridges did not change. `configs/udp.toml` runs both links over localhost; a real-time test drives the mission into DRIVE_TO_TASK over UDP. | done |
| 15 | Interactive operator CLI over the UDP adapter (reuses `fakes.operator.step`). Needs step 14. | |
| 16 | Fault clearing (CLEAR_FAULT): operator → mission → control unit; the brake and the controlled stop stop latching for good. | |
| 17 | Sensor readers and processors: ultrasonic echo → Distance, lidar scan → nearest obstacle; an option for the sim world to send raw data, so the processors run in sim too. | |
| 18 | Liveness as an Event (design note D1): iceoryx2's `notifier_dead_event` reaches the brake as an Event input; a fault-injection node tests it in sim. | |
| 19 | Cross-computer sim: the conductor's pipe protocol over a network socket. Only with a second machine (and E-13, clock alignment). | later |

The open items behind steps 15–19 are explained in `architecture.md` §8.
