"""Ultrasonic sensor, clock-driven (step 1).

Compare with larry.tutorial.ultrasonic_sensor:
- `node.wait(dt)` did two jobs (pacing + shutdown). Here a `Clock` + `Periodic`
  do pacing, and `Shutdown` does shutdown.
- Fixed-rate schedule: tick k at start + k*period, so no drift.
- The measurement takes the tick time `t` as input and never reads a clock.

Run: uv run python -m larry.nodes.ultrasonic_sensor
"""

import random
from collections.abc import Callable

import iceoryx2 as iox2

from larry.clock import NS_PER_S, Clock, Duration, MonotonicClock, Periodic, Shutdown, Time
from larry.messages import Distance

SERVICE_NAME = "distance_to_obstacle"
PERIOD: Duration = NS_PER_S // 10  # 10 Hz (R-N-01)


def measure(t: Time, rng: random.Random) -> Distance:
    """Stand-in for the sensor pipeline. Replaced by the sim world in step 4."""
    del t  # unused for now; the sim will use it
    return Distance(distance_in_meters=rng.uniform(1.5, 100.0), some_other_property=42.0)


def run(
    clock: Clock,
    shutdown: Shutdown,
    *,
    service_type: iox2.ServiceType = iox2.ServiceType.Ipc,
    period: Duration = PERIOD,
    max_ticks: int | None = None,
    seed: int = 0,
    on_tick: Callable[[Time, Distance], None] | None = None,
) -> Periodic:
    """Publish one Distance per tick until shutdown (or `max_ticks`). Returns the schedule."""
    node = (
        iox2.NodeBuilder.new()
        .name(iox2.NodeName.new("UltraSonicSensor"))
        .signal_handling_mode(iox2.SignalHandlingMode.Disabled)  # Shutdown owns signals
        .create(service_type)
    )
    service = (
        node.service_builder(iox2.ServiceName.new(SERVICE_NAME))
        .publish_subscribe(Distance)
        .open_or_create()
    )
    publisher = service.publisher_builder().create()

    rng = random.Random(seed)  # seeded: R-N-05 (replay) needs reproducible runs
    schedule = Periodic(clock, period)
    t = schedule.deadline
    ticks = 0
    while not shutdown.requested and (max_ticks is None or ticks < max_ticks):
        distance = measure(t, rng)
        publisher.send_copy(distance)
        if on_tick is not None:
            on_tick(t, distance)
        ticks += 1
        t = schedule.wait_next()
    return schedule


def main() -> None:
    shutdown = Shutdown().install()
    clock = MonotonicClock(shutdown)
    start = clock.now()
    ran = 0

    def report(t: Time, distance: Distance) -> None:
        nonlocal ran
        ran += 1
        print(f"t={(t - start) / NS_PER_S:7.3f}s  {distance}")

    schedule = run(clock, shutdown, on_tick=report)
    print(f"exit: {ran} ticks ran, {schedule.late} late, {schedule.missed} missed")


if __name__ == "__main__":
    main()
