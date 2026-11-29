# Roadmap

Deferred work with no fixed step: `enhancements.md`. The current design: `architecture.md`.

| Step | Work | Status |
|---|---|---|
| 0 | Tutorial programs run. Package layout. iceoryx2 stubs. | done |
| 1 | Clocks (`larry.clock`): injected time, shutdown. | done |
| 2 | Ports and transports (in-memory, iceoryx2). | done; redone on `event-driven` |
| 3a | Message IDL: OMG IDL subset; generate `messages.py` (typed fields). MAVLink XML for the bridges. | done (`docs/idl.md`) |
| 3b | Graph spec: nodes declare ports; the graph wires them to services and checks the system. | done |
| 3c | Configuration: TOML base + overlays, node registry, check → artifact → run. | done (`docs/config.md`) |
| 4–8 | First pass on branch `step-4-outside-world`: outside world, mission logic, lockstep across processes, recording, replay. Not merged. | learned from (`lessons-learned.md`) |
| E1 | Event-driven core: four port kinds, triggers, `Schedule`, hosts, the conductor (waves). | done on `event-driven` |
| E2 | iceoryx2 for all kinds, real-time loop, launcher (one process per node), sim across processes. | done on `event-driven` |
| E3 | The real nodes and the fakes; scenarios. | done on `event-driven` |
| E4 | Recording and replay per node; what-if. | done on `event-driven` |
| E5 | UDP adapter for the links; interactive operator; timer lag in real time. | next (`architecture.md` §8) |
