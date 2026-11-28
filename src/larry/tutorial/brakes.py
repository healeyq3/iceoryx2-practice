import iceoryx2 as iox2

from larry.messages import Distance

node = iox2.NodeBuilder.new().create(iox2.ServiceType.Ipc)

# NOTE(quill): this is very similar to ZMQ message type and then PyDantic
# message you've seen
# MOREOVER, you can copy the base node class and have service subscribers,
# event subscribers, etc. that can be configured via an IDL
service = (
    node.service_builder(iox2.ServiceName.new("distance_to_obstacle"))
    .publish_subscribe(Distance)
    .open_or_create()
)

subscriber = service.subscriber_builder().create()

if __name__ == "__main__":

    try:
        while True:
            # DEBUG(quill)
            # print("in outer while")
            # TODO(quill): are we paused at this wait?
            node.wait(iox2.Duration.from_millis(1000))
            while True:
                # DEBUG(quill)
                # print("in inner while")
                # if no sample could be recieved, None is returned
                sample = subscriber.receive()
                if sample is not None:
                    data = sample.payload()
                    print("received distance:", data.contents)
                else:
                    print("sample is None; back to outer")
                    break

    except iox2.NodeWaitFailure:
        print("exit")
