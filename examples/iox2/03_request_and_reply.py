"""Pattern 3: request-response + events. An operator command gets the mission's verdict.

  uv run python examples/iox2/03_request_and_reply.py

operator (client): sends a command, notifies the server, then waits on its own
          listener with a *deadline*. A missed deadline means "no answer": retry.
mission  (server): WaitSet on its listener only. Wakes on a request, judges it,
          replies on the request's own channel, notifies the client.

Things to observe:
- the reply is correlated by iceoryx2 (the PendingResponse), not by a command-id stream;
- the server sleeps until a request comes: no 100 ms polling loop (the book's
  request-response chapter polls "to keep it simple");
- iceoryx2 allows a stream of replies per request; here each request gets exactly one verdict.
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

START_UP, LEAVE_BASE = 1, 2
ACCEPTED, TEMPORARILY_REJECTED = 1, 2
CMD = {START_UP: "START_UP", LEAVE_BASE: "LEAVE_BASE"}
VERDICT = {ACCEPTED: "ACCEPTED", TEMPORARILY_REJECTED: "TEMPORARILY_REJECTED"}


@final
class Command(ctypes.Structure):
    _fields_ = [("kind", ctypes.c_uint32), ("sent_ns", ctypes.c_int64)]
    kind: int
    sent_ns: int

    @staticmethod
    def type_name() -> str:
        return "demo::Command"


@final
class Verdict(ctypes.Structure):
    _fields_ = [("result", ctypes.c_uint32), ("sent_ns", ctypes.c_int64)]
    result: int
    sent_ns: int

    @staticmethod
    def type_name() -> str:
        return "demo::Verdict"


def open_all(node: iox2.Node, run_id: str) -> tuple[iox2.PortFactoryRequestResponse, iox2.PortFactoryEvent, iox2.PortFactoryEvent]:
    base = f"demo03/{run_id}"
    rr = node.service_builder(iox2.ServiceName.new(f"{base}/command")).request_response(Command, Verdict).open_or_create()
    to_server = node.service_builder(iox2.ServiceName.new(f"{base}/command/server")).event().open_or_create()
    to_client = node.service_builder(iox2.ServiceName.new(f"{base}/command/client")).event().open_or_create()
    return rr, to_server, to_client


def mission(run_id: str) -> None:
    node = iox2.NodeBuilder.new().create(iox2.ServiceType.Ipc)
    rr, to_server, to_client = open_all(node, run_id)
    server = rr.server_builder().create()
    wake_me = to_server.listener_builder().create()
    wake_client = to_client.notifier_builder().create()
    started = False

    waitset = iox2.WaitSetBuilder.new().create(iox2.ServiceType.Ipc)
    guard = waitset.attach_notification(wake_me)
    while True:
        fired, result = waitset.wait_and_process()
        if result != iox2.WaitSetRunResult.AllEventsHandled:
            break
        if any(a.has_event_from(guard) for a in fired):
            _ = wake_me.try_wait()
            while (req := server.receive()) is not None:
                cmd = Command.from_address(req.payload_ptr)  # a view into shared memory, valid while req lives
                lat_us = (time.monotonic_ns() - cmd.sent_ns) / 1e3
                if cmd.kind == START_UP:
                    started, verdict = True, ACCEPTED
                else:
                    verdict = ACCEPTED if started else TEMPORARILY_REJECTED
                print(f"request {CMD[cmd.kind]} (woke after {lat_us:.0f} us) -> {VERDICT[verdict]}")
                req.send_copy(Verdict(verdict, time.monotonic_ns()))
                _ = wake_client.notify()
    print("exit")


def operator(run_id: str) -> None:
    node = iox2.NodeBuilder.new().create(iox2.ServiceType.Ipc)
    rr, to_server, to_client = open_all(node, run_id)
    client = rr.client_builder().create()
    wake_server = to_server.notifier_builder().create()
    wake_me = to_client.listener_builder().create()

    waitset = iox2.WaitSetBuilder.new().create(iox2.ServiceType.Ipc)
    guard = waitset.attach_deadline(wake_me, iox2.Duration.from_millis(300))
    # LEAVE_BASE overtakes START_UP (as on the lossy link): the mission rejects it for now.
    for kind in [LEAVE_BASE, START_UP, LEAVE_BASE]:
        pending = client.send_copy(Command(kind, time.monotonic_ns()))
        _ = wake_server.notify()
        answered = False
        while not answered:
            fired, result = waitset.wait_and_process()
            if result != iox2.WaitSetRunResult.AllEventsHandled:
                return
            for a in fired:
                if a.has_missed_deadline(guard):
                    print(f"{CMD[kind]}: no verdict within 300 ms (retry would go here)")
                if a.has_event_from(guard):
                    _ = wake_me.try_wait()
                    while (resp := pending.receive()) is not None:
                        v = Verdict.from_address(resp.payload_ptr)
                        print(f"{CMD[kind]}: {VERDICT[v.result]} (reply woke me after {(time.monotonic_ns() - v.sent_ns) / 1e3:.0f} us)")
                        answered = True
    print("done")


if __name__ == "__main__":
    if len(sys.argv) == 3:
        {"mission": mission, "operator": operator}[sys.argv[1]](sys.argv[2])
    else:
        launch(__file__, [("mission", 0.0), ("operator", 0.3)], run_s=1.5)
