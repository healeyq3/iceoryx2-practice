import iceoryx2 as iox2
import random

from larry.messages import Distance

node = (
    iox2.NodeBuilder.new()
    .name(iox2.NodeName.new("UltraSonicSensor"))
    .create(iox2.ServiceType.Ipc)
)

service = (
    node.service_builder(iox2.ServiceName.new("distance_to_obstacle"))
    .publish_subscribe(Distance)
    .open_or_create()
)

publisher = service.publisher_builder().create()

def get_ultra_sonic_sensor_distance():
    return random.uniform(1.5, 100.0)

if __name__ == "__main__":

    try:
        while True:
            node.wait(iox2.Duration.from_millis(1000))

            sample = publisher.loan_uninit()
            distance = get_ultra_sonic_sensor_distance()
            sample = sample.write_payload(
                Distance(distance_in_meters=distance, some_other_property=42.0)
            )
            sample.send()

    except iox2.NodeWaitFailure:
        print("exit")
