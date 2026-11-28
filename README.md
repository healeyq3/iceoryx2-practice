## About

Small repo that walks iceoryx2's documentation's ["A Robot Nervous System" tutorial](https://ekxide.github.io/iceoryx2-book/main/getting-started/robot-nervous-system/index.html).

## Running

To start <file_name>.py node in Larry's (our toy robot) nervous system, run

```sh
uv run python -m larry.tutorial.<file_name>
```

from the command line.

## Larry's nodes (step 2+)

The same node code runs in every mode; only the runner, clock, and transport change.

```sh
# one process per node, real time (two terminals). --transport iceoryx2 (default) | zmq
uv run python -m larry.run node emergency_brake
uv run python -m larry.run node ultrasonic_sensor

# all nodes in one process, lockstep, simulated time (runs instantly):
uv run python -m larry.run lockstep --transport memory     # or: iceoryx2, zmq

uv run pytest          # includes: every transport gives the same lockstep trace

# messages are defined in idl/larry.idl; after editing it:
uv run python -m larry.idl
```

Layout: `idl/larry.idl` → `larry._messages` (messages) · `larry.graph` + `larry.system` (wiring) · `larry.clock` (time) · `larry.ports` (what nodes need) · `larry.transports` (in-memory, iceoryx2, ZeroMQ) · `larry.runtime` (runners) · `larry.nodes` (step functions). Design notes: `docs/`.
