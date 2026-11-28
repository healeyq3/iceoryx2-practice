import threading
import time

import iceoryx2 as iox2

from larry.clock import NS_PER_S, ManualClock, MonotonicClock, Periodic, Shutdown, Time
from larry.messages import Distance
from larry.nodes import ultrasonic_sensor

MS = 1_000_000


def test_manual_clock_periodic_is_exact() -> None:
    clock = ManualClock(t=5 * NS_PER_S)
    schedule = Periodic(clock, period=100 * MS)
    times = [schedule.deadline] + [schedule.wait_next() for _ in range(99)]
    assert times == [5 * NS_PER_S + k * 100 * MS for k in range(100)]
    assert clock.now() == times[-1]
    assert (schedule.late, schedule.missed) == (0, 0)


def test_periodic_overrun_runs_late_tick_and_skips_whole_periods() -> None:
    clock = ManualClock()
    schedule = Periodic(clock, period=100 * MS)
    clock.advance(30 * MS)  # tick 0 work: fits
    assert schedule.wait_next() == 100 * MS
    clock.advance(250 * MS)  # tick 1 work overruns: now = 350 ms
    # tick 2 (200 ms) and tick 3 (300 ms) are both past. Skip 2, run 3 at once.
    assert schedule.wait_next() == 300 * MS
    assert (schedule.k, schedule.late, schedule.missed) == (3, 1, 1)
    assert clock.now() == 350 * MS  # running late: the clock did not move


def test_sensor_runs_100_ticks_on_manual_clock_fast_and_exact() -> None:
    node = iox2.NodeBuilder.new().create(iox2.ServiceType.Local)
    subscriber = (
        node.service_builder(iox2.ServiceName.new(ultrasonic_sensor.SERVICE_NAME))
        .publish_subscribe(Distance)
        .open_or_create()
        .subscriber_builder()
        .create()
    )
    seen: list[Time] = []

    def check_delivery(t: Time, sent: Distance) -> None:
        # Receive while the publisher is alive: samples live in the publisher's
        # shared-memory segment and vanish when its node is dropped.
        sample = subscriber.receive()
        assert sample is not None
        assert sample.payload().contents.distance_in_meters == sent.distance_in_meters
        seen.append(t)

    t0 = time.monotonic()
    ultrasonic_sensor.run(
        ManualClock(),
        Shutdown(),
        service_type=iox2.ServiceType.Local,
        max_ticks=100,
        on_tick=check_delivery,
    )
    elapsed = time.monotonic() - t0

    assert elapsed < 1.0
    assert seen == [k * ultrasonic_sensor.PERIOD for k in range(100)]


def test_sensor_is_reproducible_with_seed() -> None:
    def distances() -> list[float]:
        out: list[float] = []
        ultrasonic_sensor.run(
            ManualClock(),
            Shutdown(),
            service_type=iox2.ServiceType.Local,
            max_ticks=20,
            on_tick=lambda t, d: out.append(d.distance_in_meters),
        )
        return out

    assert distances() == distances()


def test_shutdown_wakes_monotonic_sleep() -> None:
    shutdown = Shutdown()
    clock = MonotonicClock(shutdown)
    threading.Timer(0.05, shutdown.request).start()
    t0 = time.monotonic()
    clock.sleep_until(clock.now() + 5 * NS_PER_S)
    assert time.monotonic() - t0 < 1.0
    assert shutdown.requested


def test_monotonic_periodic_does_not_drift() -> None:
    clock = MonotonicClock()
    period = 50 * MS
    schedule = Periodic(clock, period)
    actual: list[int] = []
    for _ in range(10):
        time.sleep(0.010)  # 10 ms of "work" per tick
        schedule.wait_next()
        actual.append(clock.now())
    # Tick k fires at start + k*period. A relative sleep would drift by 10 ms/tick.
    errors_ms = [(a - (schedule.start + (k + 1) * period)) / MS for k, a in enumerate(actual)]
    assert max(errors_ms) < 10.0, errors_ms
    assert (schedule.late, schedule.missed) == (0, 0)
