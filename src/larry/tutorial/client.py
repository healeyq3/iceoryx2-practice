import iceoryx2 as iox2

from larry.messages import Position
from larry.messages import State

node = iox2.NodeBuilder.new().create(iox2.ServiceType.Ipc)

service = (
    node.service_builder(iox2.ServiceName.new("autopilot"))
    .request_response(Position, State)
    .open_or_create()
)

client = service.client_builder().create()

if __name__ == "__main__":
    request = client.loan_uninit()
    position = Position()
    position.position[0] = 123.456
    position.position[1] = 789.1
    request = request.write_payload(position)
    pending_response = request.send()

    try:
        while True:
            node.wait(iox2.Duration.from_millis(100))

            while True:
                response = pending_response.receive()

                if response is None:
                    break

                print(f"Larry's new position: {response}")

                if not pending_response.is_connected:
                    print("response is no longer connected")

            # break out of outer loop if user has pressed stop

    except iox2.NodeWaitFailure:
        print("exit")
