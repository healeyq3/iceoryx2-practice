## About

A learning repo: the nervous system of a toy autonomous car ("Larry"), built on [iceoryx2](https://ekxide.github.io/iceoryx2-book/main/getting-started/robot-nervous-system/index.html).
It started from the iceoryx2 book's "A Robot Nervous System" tutorial (that code is in git history at `4d07163`).

- The system it is designed against: `docs/about-larry.md`.
- **The architecture, and where to start reading: `docs/architecture.md`.**
- The execution model (logical time, waves, processes): `docs/lockstep.md`.

## Running

The same node code runs in every mode; only what owns time changes (the conductor in sim, a clock in real time).
One node per process: the launcher creates the iceoryx2 services, then starts one process per node.

```sh
# the whole system in sim: the mission unit plus the world, a fake control unit, a fake operator (15 processes)
uv run larry sim configs/larry.toml -O configs/sim.toml --until 90 --show mission

# the same in real time
uv run larry real configs/larry.toml -O configs/sim.toml --duration 30 --show mission

# both MAVLink links over real UDP sockets on localhost (real time only)
uv run larry real configs/larry.toml -O configs/udp.toml --duration 30 --show mission

# scenarios (overlays): an obstacle; a low battery
uv run larry sim configs/larry.toml -O configs/obstacle.toml --until 40 --show mission --show emergency_brake
uv run larry sim configs/larry.toml -O configs/battery_low.toml --until 60 --show mission

# record any run, then replay every node (outputs must match exactly), or ask "what if"
uv run larry real configs/larry.toml -O configs/sim.toml --duration 10 --record build/rec
uv run larry replay build/rec
uv run larry replay build/rec --set trajectory.cruise_mps=1.0

# check a config and write the deployable artifact
uv run larry check configs/larry.toml -o build/larry.json

uv run pytest            # about 30 s; includes the 15-process sim and real-time runs
uv run basedpyright      # strict: 0 errors, 0 warnings

# messages are defined in idl/larry.idl (and idl/larry_mavlink.xml for the bridges); after editing:
uv run larry gen
```

`examples/iox2/`: four small programs that use iceoryx2 directly (the patterns the design builds on).

## Layout

`uv run larry --help` lists the commands. `src/larry/`, one directory per layer (`docs/architecture.md` §5):

| Directory | Role |
|---|---|
| `core/` | the node contract: ports (data flow), triggers (control flow), the node base, time |
| `nodes/` | the mission unit's nodes, one directory per kind prefix (`safety/`, `perception/`, `health/`, `mission/`, `guidance/`, `bridges/`) |
| `system/` | the graph and its checks; TOML → checked graph → artifact |
| `runtime/` | the runner (step, then commit), the transports, the conductor (sim), the real-time loop, processes |
| `record/` | per-node recording; exact replay and what-if |
| `mavlink/` | the bridges' wire format and reliable commands |
| `idl/` → `messages.py` | the message generator and the generated messages (`idl/larry.idl`) |
| `cli.py` | the `larry` command |

`src/fakes/`: the world outside the mission unit, for sim.
