# Roadmap

Deferred work with no fixed step: `enhancements.md`. Decisions that need the owner: `open-questions.md`.

| Step | Work | Status |
|---|---|---|
| 0 | Tutorial programs run. Package layout. iceoryx2 stubs. (Tutorial code removed after step 3; see git history at `4d07163`.) | done |
| 1 | Clocks (`larry.clock`): injected time, fixed-rate schedule, shutdown. | done |
| 2 | Ports, runners, transports (in-memory, iceoryx2, ZeroMQ with end-of-tick markers). | done |
| 3b | Graph spec (`larry.graph`, `larry.system`): nodes declare port names and types; the graph wires ports to services and checks the system. `Graph.replace` swaps a node for an adapter. Typed events (IntEnum). | done |
| 3a | Message IDL: compare an OMG IDL subset with FlatBuffers on the real messages; generate `messages.py`. MAVLink XML is a third IDL (`pymavlink`). | done (`docs/idl.md`, `larry.idl`) |
| 3c | Configuration (`docs/config.md`): TOML base + overlays, node registry, check → artifact → run pipeline. Tutorial code removed. `step` parameters positional-only. | done |
| 4 | The outside world: fake control unit + sim world (dynamics, sensor-pipeline outputs), fake operator (`src/fakes/`); MAVLink bridges (operator link with ack + retry). Free-running first. | done. 4a: `Header` stamps (E-12), sim world, fake control unit, `configs/sim.toml`. 4b: MAVLink dialect and bridges, seeded lossy link, fake operator, `configs/sim_mavlink.toml` (`bridges.md`). New deferred items: E-13 to E-17. |
| 5 | Mission logic: state machine (phases, authority handover), straight-line planner and trajectory, obstacle fusion, battery low → return to base. | done (`mission.md`). Handover: latest-value maneuver request + CU status echo. Operator acks carry the state machine's verdict (E-14); commands judged on their merits, TEMPORARILY_REJECTED → retry (E-15, proposal OQ-02). E-03 not needed (`mission.md` §9). Overlays `require` others (OQ-03). Scenarios: `sim.toml` (obstacle), `battery_low.toml`, each also over MAVLink. Open: `open-questions.md` OQ-01 to OQ-16. |
| 6 | Lockstep across processes and computers: external runner; end-of-tick markers over iceoryx2 (inside the MU) and MAVLink (outside; design sketch in `bridges.md` §6). Decide E-04. | done (`lockstep.md` §6, `bridges.md` §6). `larry.run cosim`: the runner grants ticks over ZMQ and owns time only; each process runs `run_ticks` on the granted ticks. Ticks in the iceoryx2 user header plus marker samples; `LARRY_TICK` on MAVLink (it also carries the frames' stamp). Traces equal the one-process traces bit for bit on every scenario (`tests/test_cosim.py`). E-04: keep one tick per hop; proposal OQ-17. New: E-18, E-19, OQ-17 to OQ-22. One host only (OQ-21). |
| 7 | Recording: `iox2 service record` vs MCAP; record tick inputs. Needs E-08. | |
| 8 | Replay: a replayer replaces the bridges; bit-for-bit output check. | |
