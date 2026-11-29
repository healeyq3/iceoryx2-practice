"""Pattern 2: state (blackboard) + "it changed" (event). The mission phase is a value, not a stream.

  uv run python examples/iox2/02_state_and_change.py

mission:  owns the blackboard. Keys: PHASE (u32), GOAL (struct). Writes a new phase
          only when it changes, then notifies with that entry's id.
planner:  WaitSet on the listener. Wakes only on a change, reads the *current* value.
late:     starts 1.2 s after the others. Reads the current phase at once, with no
          history and no republishing: the blackboard holds the value.

Things to observe:
- no "publish every tick, keep the latest in the reader" (the branch's hack);
- the event payload is the entry id: "which value changed", not the value;
- the generation counter (BlackboardValue) tells a reader whether its copy is still current.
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

PHASE, GOAL = 0, 1
PHASES = ["IDLE_AT_BASE", "READY", "LEAVE_BASE", "DRIVE_TO_TASK", "RETURN_TO_BASE"]


@final
class Goal(ctypes.Structure):
    _fields_ = [("x", ctypes.c_double), ("y", ctypes.c_double)]
    x: float
    y: float

    @staticmethod
    def type_name() -> str:
        return "demo::Goal"


def name(run_id: str) -> iox2.ServiceName:
    return iox2.ServiceName.new(f"demo02/{run_id}/mission")


def mission(run_id: str) -> None:
    node = iox2.NodeBuilder.new().create(iox2.ServiceType.Ipc)
    board = (
        node.service_builder(name(run_id))
        .blackboard_creator(ctypes.c_uint64)
        .add(ctypes.c_uint64(PHASE), ctypes.c_uint32(0))
        .add(ctypes.c_uint64(GOAL), Goal(0.0, 0.0))
        .create()
    )
    notifier = node.service_builder(name(run_id)).event().open_or_create().notifier_builder().create()
    writer = board.writer_builder().create()
    phase = writer.entry(ctypes.c_uint64(PHASE), ctypes.c_uint32)
    goal = writer.entry(ctypes.c_uint64(GOAL), Goal)

    waitset = iox2.WaitSetBuilder.new().create(iox2.ServiceType.Ipc)
    tick = waitset.attach_interval(iox2.Duration.from_millis(400))
    k = 0
    while True:
        fired, result = waitset.wait_and_process()
        if result != iox2.WaitSetRunResult.AllEventsHandled:
            break
        if any(a.has_event_from(tick) for a in fired) and k + 1 < len(PHASES):
            k += 1
            if PHASES[k] == "DRIVE_TO_TASK":
                goal.update_with_copy(Goal(40.0, 0.0))
                _ = notifier.notify_with_custom_event_id(goal.entry_id)
            phase.update_with_copy(ctypes.c_uint32(k))
            _ = notifier.notify_with_custom_event_id(phase.entry_id)  # "PHASE changed"
            print(f"phase := {PHASES[k]}")
    print("exit")


def open_board(node: iox2.Node, run_id: str) -> iox2.PortFactoryBlackboard:
    while True:  # the owner may not have created it yet
        try:
            return node.service_builder(name(run_id)).blackboard_opener(ctypes.c_uint64).open()
        except Exception:  # noqa: BLE001
            time.sleep(0.01)


def planner(run_id: str) -> None:
    node = iox2.NodeBuilder.new().create(iox2.ServiceType.Ipc)
    board = open_board(node, run_id)
    listener = node.service_builder(name(run_id)).event().open_or_create().listener_builder().create()
    reader = board.reader_builder().create()
    phase = reader.entry(ctypes.c_uint64(PHASE), ctypes.c_uint32)
    goal = reader.entry(ctypes.c_uint64(GOAL), Goal)

    waitset = iox2.WaitSetBuilder.new().create(iox2.ServiceType.Ipc)
    guard = waitset.attach_notification(listener)
    while True:
        fired, result = waitset.wait_and_process()
        if result != iox2.WaitSetRunResult.AllEventsHandled:
            break
        if any(a.has_event_from(guard) for a in fired):
            changed = {e.id.as_value for e in listener.try_wait()}
            if goal.entry_id.as_value in changed:
                g = goal.get().decode_as(Goal)
                print(f"woke: GOAL changed -> ({g.x}, {g.y})")
            if phase.entry_id.as_value in changed:
                v = phase.get()
                print(f"woke: PHASE changed -> {PHASES[v.decode_as(ctypes.c_uint32).value]}")
    print("exit")


def late(run_id: str) -> None:
    node = iox2.NodeBuilder.new().create(iox2.ServiceType.Ipc)
    board = open_board(node, run_id)
    reader = board.reader_builder().create()
    phase = reader.entry(ctypes.c_uint64(PHASE), ctypes.c_uint32)
    v = phase.get()
    print(f"joined late; current phase is {PHASES[v.decode_as(ctypes.c_uint32).value]} (no history needed)")
    time.sleep(0.5)
    print(f"0.5 s later my copy is up to date: {phase.is_up_to_date(v)}")


if __name__ == "__main__":
    if len(sys.argv) == 3:
        {"mission": mission, "planner": planner, "late": late}[sys.argv[1]](sys.argv[2])
    else:
        launch(__file__, [("mission", 0.0), ("planner", 0.1), ("late", 1.0)], run_s=2.0)
