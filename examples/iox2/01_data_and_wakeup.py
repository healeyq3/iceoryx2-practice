"""Pattern 1: data flow + control flow. Pub-sub carries the data, an event wakes the reader.

  uv run python examples/iox2/01_data_and_wakeup.py

sensor: WaitSet with an *interval* (100 ms). Each wakeup: send a Distance, then notify.
brake:  WaitSet with a *deadline* on the listener (250 ms). No timer, no polling.
        - on a notification: consume it (try_wait), drain the subscriber, decide;
        - on a missed deadline: the sensor is late or dead.
The launcher kills the sensor at 1.5 s (SIGKILL), so the brake sees the missed deadline.

Things to observe:
- wake latency (publish -> brake reacts) is microseconds, not up to one period;
- the brake never wakes when nothing happened;
- the WaitSet owns the clock here (interval, deadline). Larry cannot inject time into it.
"""

# The Structures declare their field types for the checker; ctypes creates the
# fields from _fields_ in Structure.__init__, which the rule below cannot see.
# pyright: reportUninitializedInstanceVariable=false

import ctypes
import sys
import time
from typing import final

import iceoryx2 as iox2
from _launch import launch


@final
class Distance(ctypes.Structure):
    _fields_ = [("sent_ns", ctypes.c_int64), ("meters", ctypes.c_double)]
    sent_ns: int
    meters: float

    @staticmethod
    def type_name() -> str:
        return "demo::Distance"


SENT, SENSOR_DIED = 1, 2


def services(node: iox2.Node, run_id: str) -> tuple[iox2.PortFactoryPublishSubscribe, iox2.PortFactoryEvent]:
    name = iox2.ServiceName.new(f"demo01/{run_id}/distance")
    pubsub = node.service_builder(name).publish_subscribe(Distance).open_or_create()
    # Same name, second messaging pattern: the control-flow channel for this data.
    event = (
        node.service_builder(name)
        .event()
        .notifier_dead_event(iox2.EventId.new(SENSOR_DIED))  # emitted when a dead notifier's node is cleaned up
        .open_or_create()
    )
    return pubsub, event


def sensor(run_id: str) -> None:
    node = iox2.NodeBuilder.new().create(iox2.ServiceType.Ipc)
    pubsub, event = services(node, run_id)
    publisher = pubsub.publisher_builder().create()
    notifier = event.notifier_builder().default_event_id(iox2.EventId.new(SENT)).create()

    waitset = iox2.WaitSetBuilder.new().create(iox2.ServiceType.Ipc)
    tick = waitset.attach_interval(iox2.Duration.from_millis(100))
    meters = 12.0
    while True:
        fired, result = waitset.wait_and_process()
        if result != iox2.WaitSetRunResult.AllEventsHandled:
            break
        for a in fired:
            if a.has_event_from(tick):
                meters -= 1.0
                _ = publisher.send_copy(Distance(time.monotonic_ns(), meters))
                _ = notifier.notify()  # data first, then the wakeup: the reader always finds the sample
    print("exit")


def brake(run_id: str) -> None:
    node = iox2.NodeBuilder.new().create(iox2.ServiceType.Ipc)
    pubsub, event = services(node, run_id)
    subscriber = pubsub.subscriber_builder().create()
    listener = event.listener_builder().create()

    waitset = iox2.WaitSetBuilder.new().create(iox2.ServiceType.Ipc)
    guard = waitset.attach_deadline(listener, iox2.Duration.from_millis(250))
    print("waiting (no timer)")
    while True:
        fired, result = waitset.wait_and_process()
        if result != iox2.WaitSetRunResult.AllEventsHandled:
            break
        for a in fired:
            if a.has_missed_deadline(guard):
                print("MISSED DEADLINE: no distance for 250 ms -> controlled stop; check for dead nodes")
                # Cleaning up a dead node emits the service's notifier_dead_event to all listeners.
                print(f"  try_cleanup_dead_nodes: {node.try_cleanup_dead_nodes()}")
            if a.has_event_from(guard):
                ids = {e.id.as_value for e in listener.try_wait()}  # MUST consume, or the WaitSet spins
                if SENSOR_DIED in ids:
                    print("event: sensor's node was found dead")
                while (s := subscriber.receive()) is not None:
                    d = Distance.from_address(s.payload_ptr)  # a view into shared memory, valid while s lives
                    lat_us = (time.monotonic_ns() - d.sent_ns) / 1e3
                    act = "BRAKE" if d.meters < 5.0 else "ok"
                    print(f"distance {d.meters:4.1f} m  wake latency {lat_us:6.1f} us  {act}")
    print("exit")


if __name__ == "__main__":
    if len(sys.argv) == 3:
        {"sensor": sensor, "brake": brake}[sys.argv[1]](sys.argv[2])
    else:
        launch(__file__, [("brake", 0.0), ("sensor", 0.3)], run_s=2.3, stop_first={"sensor": 1.5})
