"""iceoryx2 transport: the four port kinds on iceoryx2 services (docs/architecture.md §4).

| Port kind | Data service (name S)                   | Wakeup                                       |
|-----------|-----------------------------------------|----------------------------------------------|
| Stream    | publish-subscribe S, Stream<T> payload  | event service S (writer notifies)            |
| State     | blackboard S, one key, State<T> value   | event service S (writer notifies)            |
| Event     | event service S itself (the ids)        | the same event service                       |
| Request   | request-response S, Request<Q>/Reply<R> | event S (to the server), S/reply/<client>    |

Payloads are envelopes: the message plus the write time t (and for State a
write count, for requests the client name and sequence number). Readers copy
the message out of shared memory at once.

`IoxServices` creates every service of a graph, sized from the graph, before
any node starts (the iceoryx2 book's "central daemon" pattern). Node processes only
open services. The process that holds IoxServices (the launcher) keeps them
alive.

`IoxTransport.waiter` makes the real-time loop's only blocking call: one
WaitSet over the watched inputs' listeners and the shutdown fd. Intervals and
deadlines are never attached: they read iceoryx2's own clock, and the
Schedule (larry.core.triggers) owns time.
"""

import ctypes
from collections.abc import Callable, Iterable
from typing import Any, Final, Literal, cast, final, override

import iceoryx2 as iox2

from larry.core.clock import Duration, Time
from larry.system.graph import EventService, Graph, RequestService, Service, StateService, StreamService
from larry.core.message import Message
from larry.core.ports import Incoming, ReplyIn, RequestId, Response, StreamIn
from larry.runtime.transport import (
    AbstractClient,
    AbstractEventReader,
    AbstractEventWriter,
    AbstractServer,
    AbstractStateReader,
    AbstractStateWriter,
    AbstractStreamReader,
    AbstractStreamWriter,
    AbstractTransport,
    AbstractWaiter,
    Stored,
)

CLIENT_NAME_LEN: Final = 64
WRITTEN: Final = iox2.EventId.new(0)
"""The event id of a data service's "written" notification."""
_KEY: Final = ctypes.c_uint64(0)
"""The one blackboard key of a State service."""

type Kind = Literal["Stream", "State", "Request", "Reply"]

_ENVELOPES: dict[tuple[Kind, type[Message]], type[ctypes.Structure]] = {}


def envelope(kind: Kind, body: type[Message]) -> type[ctypes.Structure]:
    """The payload type of a service: the message plus what the transport needs."""
    key = (kind, body)
    if key not in _ENVELOPES:
        head: list[tuple[str, Any]] = {
            "Stream": [("t", ctypes.c_int64)],
            "State": [("t", ctypes.c_int64), ("seq", ctypes.c_uint64)],
            "Request": [("t", ctypes.c_int64), ("seq", ctypes.c_uint64), ("client", ctypes.c_char * CLIENT_NAME_LEN)],
            "Reply": [("t", ctypes.c_int64), ("seq", ctypes.c_uint64)],
        }[kind]
        type_name = f"larry::{kind}<{body.IDL_NAME}>"
        namespace: dict[str, object] = {"_fields_": [*head, ("body", body)], "type_name": staticmethod(lambda: type_name)}
        _ENVELOPES[key] = cast(type[ctypes.Structure], type(f"{kind}_{body.__name__}", (ctypes.Structure,), namespace))
    return _ENVELOPES[key]


def _body[T: Message](env: ctypes.Structure, type_: type[T]) -> T:
    """An owned copy of the message inside an envelope."""
    return type_.from_buffer_copy(getattr(env, "body"))


def _name(prefix: str, service: str, *rest: str) -> iox2.ServiceName:
    return iox2.ServiceName.new("/".join((prefix, service, *rest)))


def _node(name: str, service_type: iox2.ServiceType) -> iox2.Node:
    return (
        iox2.NodeBuilder.new()
        .name(iox2.NodeName.new(name))
        .signal_handling_mode(iox2.SignalHandlingMode.Disabled)  # larry.core.clock.Shutdown owns the signals
        .create(service_type)
    )


# --- service creation (the launcher) -------------------------------------------------------------


@final
class IoxServices:
    """Creates and holds every service of `graph`. Create it before any runner opens a service."""

    __slots__ = ("node", "_held")

    def __init__(self, graph: Graph, prefix: str, service_type: iox2.ServiceType = iox2.ServiceType.Ipc) -> None:
        self.node = _node("larry-launcher", service_type)
        self._held: list[object] = []
        nodes = len(graph.instances) + 2  # every instance, the launcher, one spare (a recorder)
        readers: dict[str, int] = {}
        depth: dict[str, int] = {}
        clients: dict[str, list[str]] = {}
        for inst in graph.instances:
            for port, spec in inst.inputs.items():
                s = inst.service(port)
                readers[s] = readers.get(s, 0) + 1
                if isinstance(spec, StreamIn):
                    depth[s] = max(depth.get(s, 1), spec.depth)
                if isinstance(spec, ReplyIn):
                    clients.setdefault(s, []).append(inst.name)
        for name, service in graph.services.items():
            self._create(prefix, name, service, nodes, readers.get(name, 0) + 1, depth.get(name, 1), clients.get(name, []))

    def _event(self, name: iox2.ServiceName, nodes: int) -> None:
        self._held.append(
            self.node.service_builder(name).event().max_nodes(nodes).max_notifiers(nodes).max_listeners(nodes).create()
        )

    def _create(self, prefix: str, name: str, service: Service, nodes: int, readers: int, depth: int, clients: list[str]) -> None:
        sn = _name(prefix, name)
        b = self.node.service_builder(sn)
        match service:
            case StreamService(type=t):
                self._held.append(
                    b.publish_subscribe(envelope("Stream", t))
                    .max_nodes(nodes)
                    .max_publishers(1)
                    .max_subscribers(readers)
                    .subscriber_max_buffer_size(depth)
                    .history_size(0)
                    .enable_safe_overflow(True)
                    .create()
                )
                self._event(sn, nodes)
            case StateService(type=t):
                slot = envelope("State", t)
                self._held.append(
                    b.blackboard_creator(ctypes.c_uint64).max_nodes(nodes).max_readers(readers).add(_KEY, slot()).create()
                )
                self._event(sn, nodes)
            case EventService():
                self._event(sn, nodes)
            case RequestService(request=q, reply=r):
                self._held.append(
                    b.request_response(envelope("Request", q), envelope("Reply", r))
                    .max_nodes(nodes)
                    .max_servers(1)
                    .max_clients(max(len(clients), 1))
                    .create()
                )
                self._event(sn, nodes)
                for c in clients:
                    self._event(_name(prefix, name, "reply", c), nodes)


# --- endpoints ----------------------------------------------------------------------------------


@final
class _Inbox:
    """An event service's listener plus the ids pulled from it but not yet taken.

    An Event input's reader and the waiter share one inbox: the waiter must drain
    the listener (or the WaitSet wakes again at once), but the ids are the data.
    """

    __slots__ = ("listener", "_pending")

    def __init__(self, listener: iox2.Listener) -> None:
        self.listener = listener
        self._pending: set[int] = set()

    def pull(self) -> None:
        self._pending |= {e.id.as_value for e in self.listener.try_wait()}

    def take(self) -> frozenset[int]:
        self.pull()
        out = frozenset(self._pending)
        self._pending.clear()
        return out


@final
class _StreamReader[T: Message](AbstractStreamReader[T]):
    __slots__ = ("_sub", "_env", "_type")

    def __init__(self, sub: iox2.Subscriber, env: type[ctypes.Structure], type_: type[T]) -> None:
        self._sub, self._env, self._type = sub, env, type_

    @override
    def take(self) -> tuple[T, ...]:
        out: list[T] = []
        while (sample := self._sub.receive()) is not None:
            out.append(_body(self._env.from_address(sample.payload_ptr), self._type))
        return tuple(out)


@final
class _StreamWriter[T: Message](AbstractStreamWriter[T]):
    __slots__ = ("_pub", "_env", "_notify")

    def __init__(self, pub: iox2.Publisher, env: type[ctypes.Structure], notify: Callable[[], None]) -> None:
        self._pub, self._env, self._notify = pub, env, notify

    @override
    def write(self, t: Time, msg: T) -> None:
        _ = self._pub.send_copy(self._env(t, msg))
        self._notify()


@final
class _StateReader[T: Message](AbstractStateReader[T]):
    __slots__ = ("_entry", "_env", "_type")

    def __init__(self, entry: iox2.EntryHandle, env: type[ctypes.Structure], type_: type[T]) -> None:
        self._entry, self._env, self._type = entry, env, type_

    @override
    def read(self) -> Stored[T] | None:
        slot = self._entry.get().decode_as(self._env)
        seq = int(getattr(slot, "seq"))
        if seq == 0:
            return None
        return Stored(_body(slot, self._type), int(getattr(slot, "t")), seq)


@final
class _StateWriter[T: Message](AbstractStateWriter[T]):
    __slots__ = ("_entry", "_env", "_notify", "_seq")

    def __init__(self, entry: iox2.EntryHandleMut, env: type[ctypes.Structure], notify: Callable[[], None]) -> None:
        self._entry, self._env, self._notify = entry, env, notify
        self._seq = 0

    @override
    def write(self, t: Time, value: T) -> None:
        self._seq += 1
        self._entry.update_with_copy(self._env(t, self._seq, value))
        self._notify()


@final
class _EventReader(AbstractEventReader):
    __slots__ = ("_inbox",)

    def __init__(self, inbox: _Inbox) -> None:
        self._inbox = inbox

    @override
    def take(self) -> frozenset[int]:
        return self._inbox.take()


@final
class _EventWriter(AbstractEventWriter):
    __slots__ = ("_notifier",)

    def __init__(self, notifier: iox2.Notifier) -> None:
        self._notifier = notifier

    @override
    def write(self, t: Time, ids: frozenset[int]) -> None:
        for i in sorted(ids):
            _ = self._notifier.notify_with_custom_event_id(iox2.EventId.new(i))


@final
class _Server[Q: Message, R: Message](AbstractServer[Q, R]):
    __slots__ = ("_server", "_req", "_rep", "_q", "_notify_client", "_active")

    def __init__(
        self,
        server: iox2.Server,
        req: type[ctypes.Structure],
        rep: type[ctypes.Structure],
        q: type[Q],
        notify_client: Callable[[str], None],
    ) -> None:
        self._server, self._req, self._rep, self._q, self._notify_client = server, req, rep, q, notify_client
        self._active: dict[RequestId, iox2.ActiveRequest] = {}

    @override
    def take(self) -> tuple[Incoming[Q], ...]:
        got: list[Incoming[Q]] = []
        while (req := self._server.receive()) is not None:
            env = self._req.from_address(req.payload_ptr)
            client = bytes(getattr(env, "client")).decode()
            rid = RequestId(client, int(getattr(env, "seq")))
            self._active[rid] = req
            got.append(Incoming(rid, _body(env, self._q)))
        return tuple(sorted(got, key=lambda r: r.id))

    @override
    def reply(self, t: Time, to: RequestId, response: R) -> None:
        req = self._active.pop(to)
        req.send_copy(self._rep(t, to.seq, response))
        self._notify_client(to.client)


@final
class _Client[Q: Message, R: Message](AbstractClient[Q, R]):
    __slots__ = ("_client", "_req", "_rep", "_r", "_name", "_notify", "_pending")

    def __init__(
        self,
        client: iox2.Client,
        req: type[ctypes.Structure],
        rep: type[ctypes.Structure],
        r: type[R],
        name: bytes,
        notify: Callable[[], None],
    ) -> None:
        self._client, self._req, self._rep, self._r, self._name, self._notify = client, req, rep, r, name, notify
        self._pending: list[iox2.PendingResponse] = []

    @override
    def send(self, t: Time, seq: int, request: Q) -> None:
        self._pending.append(self._client.send_copy(self._req(t, seq, self._name, request)))
        self._notify()

    @override
    def take(self) -> tuple[Response[R], ...]:
        got: list[Response[R]] = []
        still: list[iox2.PendingResponse] = []
        for pending in self._pending:
            answered = False
            while (resp := pending.receive()) is not None:
                env = self._rep.from_address(resp.payload_ptr)
                got.append(Response(int(getattr(env, "seq")), _body(env, self._r)))
                answered = True
            if not answered:
                still.append(pending)  # one reply per request: keep only the unanswered ones
        self._pending = still
        return tuple(sorted(got, key=lambda r: r.seq))


# --- the transport ------------------------------------------------------------------------------


@final
class IoxTransport(AbstractTransport):
    """One node's iceoryx2 connection. Opens services that IoxServices created."""

    __slots__ = ("node", "_name", "_prefix", "_type", "_inboxes", "_events")

    def __init__(self, node_name: str, prefix: str, service_type: iox2.ServiceType = iox2.ServiceType.Ipc) -> None:
        if len(node_name.encode()) >= CLIENT_NAME_LEN:
            raise ValueError(f"node name {node_name!r} is longer than {CLIENT_NAME_LEN - 1} bytes")
        self.node = _node(node_name, service_type)
        self._name, self._prefix, self._type = node_name, prefix, service_type
        self._inboxes: dict[str, _Inbox] = {}
        self._events: dict[str, iox2.PortFactoryEvent] = {}

    def _event(self, *parts: str) -> iox2.PortFactoryEvent:
        key = "/".join(parts)
        if key not in self._events:
            self._events[key] = self.node.service_builder(_name(self._prefix, *parts)).event().open()
        return self._events[key]

    def _notifier(self, *parts: str) -> Callable[[], None]:
        notifier = self._event(*parts).notifier_builder().default_event_id(WRITTEN).create()

        def notify() -> None:
            _ = notifier.notify()

        return notify

    def _open(self, service: str) -> iox2.ServiceBuilder:
        return self.node.service_builder(_name(self._prefix, service))

    @override
    def stream_reader[T: Message](self, service: str, type_: type[T], depth: int) -> AbstractStreamReader[T]:
        env = envelope("Stream", type_)
        sub = self._open(service).publish_subscribe(env).open().subscriber_builder().buffer_size(depth).create()
        return _StreamReader(sub, env, type_)

    @override
    def stream_writer[T: Message](self, service: str, type_: type[T]) -> AbstractStreamWriter[T]:
        env = envelope("Stream", type_)
        pub = self._open(service).publish_subscribe(env).open().publisher_builder().create()
        return _StreamWriter(pub, env, self._notifier(service))

    @override
    def state_reader[T: Message](self, service: str, type_: type[T]) -> AbstractStateReader[T]:
        env = envelope("State", type_)
        reader = self._open(service).blackboard_opener(ctypes.c_uint64).open().reader_builder().create()
        return _StateReader(reader.entry(_KEY, env), env, type_)

    @override
    def state_writer[T: Message](self, service: str, type_: type[T]) -> AbstractStateWriter[T]:
        env = envelope("State", type_)
        writer = self._open(service).blackboard_opener(ctypes.c_uint64).open().writer_builder().create()
        return _StateWriter(writer.entry(_KEY, env), env, self._notifier(service))

    @override
    def event_reader(self, service: str) -> AbstractEventReader:
        inbox = self._inboxes.setdefault(service, _Inbox(self._event(service).listener_builder().create()))
        return _EventReader(inbox)

    @override
    def event_writer(self, service: str) -> AbstractEventWriter:
        return _EventWriter(self._event(service).notifier_builder().create())

    @override
    def server[Q: Message, R: Message](self, service: str, request: type[Q], reply: type[R]) -> AbstractServer[Q, R]:
        req, rep = envelope("Request", request), envelope("Reply", reply)
        server = self._open(service).request_response(req, rep).open().server_builder().create()
        notifiers: dict[str, Callable[[], None]] = {}

        def notify_client(client: str) -> None:
            if client not in notifiers:
                notifiers[client] = self._notifier(service, "reply", client)
            notifiers[client]()

        return _Server(server, req, rep, request, notify_client)

    @override
    def client[Q: Message, R: Message](self, service: str, request: type[Q], reply: type[R]) -> AbstractClient[Q, R]:
        req, rep = envelope("Request", request), envelope("Reply", reply)
        client = self._open(service).request_response(req, rep).open().client_builder().create()
        return _Client(client, req, rep, reply, self._name.encode(), self._notifier(service))

    def waiter(self, watched: Iterable[tuple[str, Literal["data", "event", "reply"]]], shutdown_fd: int) -> "IoxWaiter":
        """A waiter over the wakeups of `watched` inputs: (service, how it is notified)."""
        drains: dict[str, Callable[[], None]] = {}
        listeners: dict[str, iox2.Listener] = {}
        for service, how in watched:
            match how:
                case "event":
                    inbox = self._inboxes[service]  # the Event reader exists: the runner made it first
                    listeners[service], drains[service] = inbox.listener, inbox.pull
                case "data" | "reply":
                    parts = (service,) if how == "data" else (service, "reply", self._name)
                    listener = self._event(*parts).listener_builder().create()
                    listeners[service] = listener
                    drains[service] = _drainer(listener)
        return IoxWaiter(self._type, listeners, drains, shutdown_fd)


def _drainer(listener: iox2.Listener) -> Callable[[], None]:
    def drain() -> None:
        _ = listener.try_wait()

    return drain


@final
class IoxWaiter(AbstractWaiter):
    __slots__ = ("_ws", "_guards", "_drains", "_stop", "_stop_fd")

    def __init__(
        self,
        service_type: iox2.ServiceType,
        listeners: dict[str, iox2.Listener],
        drains: dict[str, Callable[[], None]],
        shutdown_fd: int,
    ) -> None:
        self._ws = iox2.WaitSetBuilder.new().signal_handling_mode(iox2.SignalHandlingMode.Disabled).create(service_type)
        self._guards = {s: self._ws.attach_notification(listener) for s, listener in listeners.items()}
        self._drains = drains
        self._stop_fd = iox2.FileDescriptor.non_owning_new(shutdown_fd)  # kept alive with the guard
        self._stop = self._ws.attach_notification_fd(self._stop_fd)

    @override
    def wait(self, timeout: Duration | None) -> frozenset[str]:
        if timeout is None:
            fired, _ = self._ws.wait_and_process()
        else:
            fired, _ = self._ws.wait_and_process_with_timeout(iox2.Duration.from_nanos(max(timeout, 0)))
        notified: set[str] = set()
        for attachment in fired:
            for service, guard in self._guards.items():
                if attachment.has_event_from(guard):
                    self._drains[service]()  # consume, or the WaitSet wakes again at once
                    notified.add(service)
        return frozenset(notified)
