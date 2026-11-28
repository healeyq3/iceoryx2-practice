import iceoryx2 as iox2

from larry.messages import battery_is_low
from larry.messages import wall_was_hit

node = iox2.NodeBuilder.new().create(iox2.ServiceType.Ipc)

event = (
    node.service_builder(iox2.ServiceName.new("system_health_events"))
    .event()
    .open_or_create()
)

listener = event.listener_builder().create()

def react_to_event(event) -> None:
    if event.id == battery_is_low:
        print("battery low light activated.")
    if event.id == wall_was_hit:
        print("hit wall; parking now.")

if __name__ == "__main__":

    try:
        while True:
            # TODO(quill) how to subscribe to multiple messages?
            # Well, looking back at system_health:
            #   - The notifier I created in system_health.py can notify of
            #       2 custom events
            #   - so this is actually listening for multiple messages
            # TODO(quill): ask claude to enhance to help me visualize
            for event in listener.blocking_wait():
                react_to_event(event)
    except iox2.ListenerWaitError:
        print("exit")
