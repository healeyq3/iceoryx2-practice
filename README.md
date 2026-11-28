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
# one process per node, real time, iceoryx2 shared memory (two terminals):
uv run python -m larry.run node emergency_brake
uv run python -m larry.run node ultrasonic_sensor

# all nodes in one process, lockstep, simulated time (runs instantly):
uv run python -m larry.run lockstep --transport memory
uv run python -m larry.run lockstep --transport iceoryx2

uv run pytest          # includes: both transports give identical lockstep traces
```

Layout: `larry.clock` (time) · `larry.ports` (what nodes need) · `larry.transports` (in-memory, iceoryx2) · `larry.runtime` (runners) · `larry.nodes` (step functions). Design notes: `docs/`.
