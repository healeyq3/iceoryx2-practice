import iceoryx2 as iox2
import random

from larry.messages import battery_is_low
from larry.messages import wall_was_hit

iox2.set_log_level_from_env_or(iox2.LogLevel.Info)

node = iox2.NodeBuilder.new().create(iox2.ServiceType.Ipc)

event = (
    node.service_builder(iox2.ServiceName.new("system_health_events"))
    .event()
    .open_or_create()
)

notifier = event.notifier_builder().create()

# NOTE(quill): these are message types that can be pulled out

battery_threshold = 0.25

def bump_sensor_was_activated() -> bool:
    return False

def battery_state() -> float:
    return random.uniform(0.0, 1.0)

if __name__ == "__main__":

    try:

        while True:
            node.wait(iox2.Duration.from_secs(1))
            if bump_sensor_was_activated():
                notifier.notify_with_custom_event_id(wall_was_hit)

            if battery_state() < battery_threshold:
                notifier.notify_with_custom_event_id(battery_is_low)

    except iox2.NodeWaitFailure:
        print("exit")
