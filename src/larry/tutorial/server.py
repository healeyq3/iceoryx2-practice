import iceoryx2 as iox2

from larry.messages import Position
from larry.messages import State

node = iox2.NodeBuilder.new().create(iox2.ServiceType.Ipc)

service = (
    node.service_builder(iox2.ServiceName.new("autopilot"))
    .request_response(Position, State)
    .open_or_create()
)

server = service.server_builder().create()

# --- Step 0 stubs: dumb stand-ins for Larry's drive system. Replaced by the
# world sim in step 4. Module-level state is deliberate throwaway here.
_current = State()
_goal: tuple[float, float] | None = None
_STEP = 10.0  # distance covered per loop iteration (no clock yet: see step 1)


def drive_to_position(goal: Position) -> None:
    # NOTE(quill): this should not take an iceoryx2 ActiveRequest,
    # but it should also **not** copy data. can we pass the pointer
    # (or whatever iceoryx2's shared memory buffer reference is)
    #
    # `active_request.payload().contents` is a plain ctypes `Position` whose
    # memory IS the shared-memory buffer (same address, no copy). It is only
    # valid while `active_request` is alive, so copy out what you keep.
    global _goal
    _goal = (goal.position[0], goal.position[1])
    print(f"driving to {_goal}")


def stop_driving() -> None:
    global _goal
    _goal = None
    _current.speed[0] = _current.speed[1] = 0.0
    print("stopped")


def arrived_at_destination() -> bool:
    if _goal is None:
        return True
    dx = _goal[0] - _current.position[0]
    dy = _goal[1] - _current.position[1]
    return (dx * dx + dy * dy) ** 0.5 < _STEP


def get_current_state() -> State:
    # Move one fixed step toward the goal each call.
    if _goal is not None:
        dx = _goal[0] - _current.position[0]
        dy = _goal[1] - _current.position[1]
        dist = (dx * dx + dy * dy) ** 0.5 or 1.0
        scale = min(_STEP, dist) / dist
        _current.speed[0], _current.speed[1] = dx * scale, dy * scale
        _current.position[0] += _current.speed[0]
        _current.position[1] += _current.speed[1]
    return _current

if __name__ == "__main__":

    active_request = None

    try:
        while True:
            node.wait(iox2.Duration.from_millis(100))

            if active_request is None:
                active_request = server.receive()
                if active_request is not None:
                    drive_to_position(active_request.payload().contents)

            if active_request is not None:
                if not active_request.is_connected:
                    stop_driving()
                    active_request = None
                elif arrived_at_destination():
                    print("arrived")
                    active_request = None
                else:
                    response = active_request.loan_uninit()
                    response = response.write_payload(get_current_state())
                    response.send()

    except iox2.NodeWaitFailure:
        print("exit")
