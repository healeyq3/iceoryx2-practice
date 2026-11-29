"""iceoryx2 transport: zero-copy shared memory between processes on one host.

The only module that imports iceoryx2. Maps larry.ports
semantics onto iceoryx2:
- Stream  -> publish-subscribe. Subscriber buffer = StreamIn.depth, with safe
  overflow (oldest dropped). Readers copy each sample out of shared memory, so
  no caller holds a view whose lifetime ends with the sample.
- Event   -> event service of the same name. iceoryx2 reports each id once per
  wait, with a count; we drop the count (see larry.ports).

Note: a sample lives in the *publisher's* shared-memory segment. If the
publisher (or its node) is dropped, its undelivered samples disappear with it.
Runners keep writers alive for the node's lifetime, so this only matters at
shutdown, and for lockstep: a node must not exit before its last outputs are read.

`IoxLockstepTransport`: lockstep across processes (larry.cosim, docs/lockstep.md §6).
Every sample carries the writer's tick in the iceoryx2 *user header* (`_Tick`),
so the payload stays the plain IDL type. After each tick the writer sends an
end-of-tick marker (a sample with `end = 1`) and notifies `<service>.tick`, an
event service that wakes the readers. Readers gate the samples by tick
(larry.transports.tick). Events become tick-tagged pub-sub samples of
`_EventId`, because an iceoryx2 event carries no data to tag. All services live
under a per-run namespace, so runs never meet each other or free-running nodes.
"""

import ctypes
import time
from collections.abc import Callable
from typing import Any, final, override

import iceoryx2 as iox2

from larry.message import Message
from larry.ports import (
    MAX_DEPTH,
    AbstractEventReader,
    AbstractEventWriter,
    AbstractStreamReader,
    AbstractStreamWriter,
    AbstractTransport,
    EventIn,
    EventOut,
    StreamIn,
    StreamOut,
)
from larry.transports.tick import TickGate


@final
class _StreamReader[T: Message](AbstractStreamReader[T]):
    __slots__ = ('_subscriber', '_type')

    def __init__(self, subscriber: iox2.Subscriber, payload_type: type[T]) -> None:
        self._subscriber = subscriber
        self._type = payload_type

    @override
    def take(self) -> tuple[T, ...]:
        out: list[T] = []
        while (sample := self._subscriber.receive()) is not None:
            # Copy out of shared memory; the sample is released when it goes away.
            out.append(self._type.from_buffer_copy(sample.payload().contents))
        return tuple(out)


@final
class _StreamWriter[T: Message](AbstractStreamWriter[T]):
    __slots__ = ('_publisher',)

    def __init__(self, publisher: iox2.Publisher) -> None:
        self._publisher = publisher

    @override
    def write(self, msg: T) -> None:
        self._publisher.send_copy(msg)


@final
class _EventReader(AbstractEventReader):
    __slots__ = ('_listener',)

    def __init__(self, listener: iox2.Listener) -> None:
        self._listener = listener

    @override
    def take(self) -> tuple[int, ...]:
        return tuple(sorted({a.id.as_value for a in self._listener.try_wait()}))


@final
class _EventWriter(AbstractEventWriter):
    __slots__ = ('_notifier',)

    def __init__(self, notifier: iox2.Notifier) -> None:
        self._notifier = notifier

    @override
    def write(self, event_id: int) -> None:
        self._notifier.notify_with_custom_event_id(iox2.EventId.new(event_id))


@final
class IoxTransport(AbstractTransport):
    """One iceoryx2 node. Use ServiceType.Local for in-process tests."""

    __slots__ = ('node_name', '_node')

    def __init__(self, node_name: str, service_type: iox2.ServiceType = iox2.ServiceType.Ipc) -> None:
        self.node_name = node_name
        self._node = (
            iox2.NodeBuilder.new()
            .name(iox2.NodeName.new(node_name))
            .signal_handling_mode(iox2.SignalHandlingMode.Disabled)  # larry.clock.Shutdown owns signals
            .create(service_type)
        )

    def _pubsub(self, service: str, payload_type: type[Message], depth: int = 1) -> iox2.PortFactoryPublishSubscribe:
        """Open the service, or create it if it does not exist.

        The creator fixes a service's settings; an opener may only *require* up
        to them. So open with what this port needs (`depth`), and create with
        room for any port (MAX_DEPTH). Using open_or_create with MAX_DEPTH would
        fail to open services created by other programs with smaller buffers.
        """

        def builder() -> iox2.ServiceBuilderPublishSubscribe:
            return self._node.service_builder(iox2.ServiceName.new(service)).publish_subscribe(payload_type)

        for _ in range(3):  # another process may create it between our open and create
            try:
                return builder().subscriber_max_buffer_size(depth).enable_safe_overflow(True).open()
            except iox2.PublishSubscribeOpenError as e:
                if "DoesNotSupportRequestedMinBufferSize" in str(e):
                    raise RuntimeError(
                        f"service {service!r} already exists with a subscriber buffer smaller than {depth}. "
                        "Another program created it with smaller settings; start larry nodes first, "
                        "or stop that program."
                    ) from e
                if "DoesNotExist" not in str(e):
                    raise
            try:
                return builder().subscriber_max_buffer_size(MAX_DEPTH).enable_safe_overflow(True).create()
            except iox2.PublishSubscribeCreateError as e:
                if "AlreadyExists" not in str(e):
                    raise
        raise RuntimeError(f"could not open or create service {service!r}")

    def _event(self, service: str) -> iox2.PortFactoryEvent:
        return self._node.service_builder(iox2.ServiceName.new(service)).event().open_or_create()

    @override
    def stream_reader[T: Message](self, port: StreamIn[T]) -> _StreamReader[T]:
        factory = self._pubsub(port.service, port.type, port.depth)
        subscriber = factory.subscriber_builder().buffer_size(port.depth).create()
        return _StreamReader(subscriber, port.type)

    @override
    def stream_writer[T: Message](self, port: StreamOut[T]) -> _StreamWriter[T]:
        return _StreamWriter(self._pubsub(port.service, port.type).publisher_builder().create())

    @override
    def event_reader(self, port: EventIn[Any]) -> _EventReader:
        return _EventReader(self._event(port.service).listener_builder().create())

    @override
    def event_writer(self, port: EventOut[Any]) -> _EventWriter:
        return _EventWriter(self._event(port.service).notifier_builder().create())


# --- lockstep across processes ----------------------------------------------------


@final
class _Tick(ctypes.Structure):
    """The user header of every lockstep sample."""

    _fields_ = [("tick", ctypes.c_int64), ("end", ctypes.c_uint8)]

    @classmethod
    def type_name(cls) -> str:
        return "larry::lockstep::Tick"


@final
class _EventId(ctypes.Structure):
    """An event id as a lockstep sample."""

    _fields_ = [("id", ctypes.c_int64)]

    @classmethod
    def type_name(cls) -> str:
        return "larry::lockstep::EventId"


_CREATE_RACE = ("AlreadyExists", "DoesNotExist", "IsBeingCreatedByAnotherInstance", "InsufficientPermissions")


def _retry_race[F](make: Callable[[], F], service: str) -> F:
    """open_or_create, retried while another process creates the same service."""
    for _ in range(50):
        try:
            return make()
        except (iox2.PublishSubscribeOpenOrCreateError, iox2.EventOpenOrCreateError) as e:
            if not any(r in str(e) for r in _CREATE_RACE):
                raise
            time.sleep(0.01)  # startup only: another process is creating the service
    raise RuntimeError(f"could not open or create lockstep service {service!r}")


@final
class _TickedPublisher:
    """Writes one lockstep service: tick-tagged samples, then a marker per tick."""

    __slots__ = ("_publisher", "_notifier", "_blank", "tick")

    def __init__(self, publisher: iox2.Publisher, notifier: iox2.Notifier, blank: ctypes.Structure) -> None:
        self._publisher = publisher
        self._notifier = notifier
        self._blank = blank  # the marker's payload: zeros
        self.tick = 0

    def send(self, payload: ctypes.Structure, end: bool = False) -> None:
        sample = self._publisher.loan_uninit()
        header = sample.user_header().contents
        header.tick, header.end = self.tick, int(end)
        sample.write_payload(payload).send()

    def end_tick(self) -> None:
        self.send(self._blank, end=True)
        self._notifier.notify()
        self.tick += 1

    def update_connections(self) -> None:
        self._publisher.update_connections()


@final
class _TickedSubscriber[P]:
    """Reads one lockstep service. `take` blocks until the writer's previous tick is complete."""

    __slots__ = ("_subscriber", "_listener", "_decode", "_gate", "_timeout_s")

    def __init__(
        self, subscriber: iox2.Subscriber, listener: iox2.Listener, decode: Callable[[Any], P], where: str, timeout_s: float
    ) -> None:
        self._subscriber = subscriber
        self._listener = listener
        self._decode = decode  # copies the payload out of shared memory
        self._gate: TickGate[P] = TickGate(where)
        self._timeout_s = timeout_s

    def _drain(self) -> None:
        while (sample := self._subscriber.receive()) is not None:
            header = sample.user_header().contents
            if header.end:
                self._gate.end(header.tick)
            else:
                self._gate.data(header.tick, self._decode(sample))

    def take(self) -> list[P]:
        deadline = time.monotonic() + self._timeout_s  # a transport timeout, not logic time
        self._drain()
        while not self._gate.complete:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(
                    f"{self._gate.where}: no end-of-tick {self._gate.need} within {self._timeout_s} s "
                    "(the writer's process stopped, or is stuck)"
                )
            self._listener.timed_wait(iox2.Duration.from_millis(max(1, int(remaining * 1000))))  # woken by the marker
            self._drain()
        return self._gate.release()


@final
class _LockstepStreamReader[T: Message](AbstractStreamReader[T]):
    __slots__ = ("_inner", "_depth")

    def __init__(self, inner: _TickedSubscriber[T], depth: int) -> None:
        self._inner = inner
        self._depth = depth

    @override
    def take(self) -> tuple[T, ...]:
        return tuple(self._inner.take()[-self._depth :])  # beyond depth, the oldest are dropped


@final
class _LockstepStreamWriter[T: Message](AbstractStreamWriter[T]):
    __slots__ = ("_inner",)

    def __init__(self, inner: _TickedPublisher) -> None:
        self._inner = inner

    @override
    def write(self, msg: T) -> None:
        self._inner.send(msg)


@final
class _LockstepEventReader(AbstractEventReader):
    __slots__ = ("_inner",)

    def __init__(self, inner: _TickedSubscriber[int]) -> None:
        self._inner = inner

    @override
    def take(self) -> tuple[int, ...]:
        return tuple(sorted(set(self._inner.take())))


@final
class _LockstepEventWriter(AbstractEventWriter):
    __slots__ = ("_inner",)

    def __init__(self, inner: _TickedPublisher) -> None:
        self._inner = inner

    @override
    def write(self, event_id: int) -> None:
        self._inner.send(_EventId(event_id))


@final
class IoxLockstepTransport(AbstractTransport):
    """One iceoryx2 node in a lockstep run across processes. Implements larry.runtime.TickSync.

    `namespace` prefixes every service name (one per run). Readers buffer
    MAX_DEPTH samples, enough for the at most two ticks a writer can be ahead
    under the runner's barrier; an overflow loses a marker and raises LockstepError.
    """

    __slots__ = ("node_name", "_node", "_namespace", "_timeout_s", "_writers")

    def __init__(
        self, node_name: str, namespace: str, service_type: iox2.ServiceType = iox2.ServiceType.Ipc, *, timeout_s: float = 10.0
    ) -> None:
        self.node_name = node_name
        self._node = (
            iox2.NodeBuilder.new()
            .name(iox2.NodeName.new(node_name))
            .signal_handling_mode(iox2.SignalHandlingMode.Disabled)
            .create(service_type)
        )
        self._namespace = namespace
        self._timeout_s = timeout_s
        self._writers: list[_TickedPublisher] = []

    def _name(self, service: str) -> str:
        return f"{self._namespace}{service}"

    def _pubsub(self, service: str, payload: type[ctypes.Structure]) -> iox2.PortFactoryPublishSubscribe:
        name = self._name(service)
        return _retry_race(
            lambda: self._node.service_builder(iox2.ServiceName.new(name))
            .publish_subscribe(payload)
            .user_header(_Tick)
            .subscriber_max_buffer_size(MAX_DEPTH)
            .enable_safe_overflow(True)
            .open_or_create(),
            name,
        )

    def _wakeup(self, service: str) -> iox2.PortFactoryEvent:
        name = self._name(service) + ".tick"
        return _retry_race(lambda: self._node.service_builder(iox2.ServiceName.new(name)).event().open_or_create(), name)

    def _subscriber[P](self, service: str, payload: type[ctypes.Structure], decode: Callable[[Any], P]) -> _TickedSubscriber[P]:
        subscriber = self._pubsub(service, payload).subscriber_builder().buffer_size(MAX_DEPTH).create()
        listener = self._wakeup(service).listener_builder().create()
        return _TickedSubscriber(subscriber, listener, decode, self._name(service), self._timeout_s)

    def _publisher(self, service: str, payload: type[ctypes.Structure]) -> _TickedPublisher:
        publisher = self._pubsub(service, payload).publisher_builder().create()
        writer = _TickedPublisher(publisher, self._wakeup(service).notifier_builder().create(), payload())
        self._writers.append(writer)
        return writer

    @override
    def stream_reader[T: Message](self, port: StreamIn[T]) -> _LockstepStreamReader[T]:
        decode: Callable[[Any], T] = lambda sample: port.type.from_buffer_copy(sample.payload().contents)  # noqa: E731
        return _LockstepStreamReader(self._subscriber(port.service, port.type, decode), port.depth)

    @override
    def stream_writer[T: Message](self, port: StreamOut[T]) -> _LockstepStreamWriter[T]:
        return _LockstepStreamWriter(self._publisher(port.service, port.type))

    @override
    def event_reader(self, port: EventIn[Any]) -> _LockstepEventReader:
        decode: Callable[[Any], int] = lambda sample: int(sample.payload().contents.id)  # noqa: E731
        return _LockstepEventReader(self._subscriber(port.service, _EventId, decode))

    @override
    def event_writer(self, port: EventOut[Any]) -> _LockstepEventWriter:
        return _LockstepEventWriter(self._publisher(port.service, _EventId))

    # --- larry.runtime.TickSync ---
    def ready(self) -> None:
        """Call when every process has created its ports (the runner's start barrier)."""
        for w in self._writers:
            w.update_connections()

    def end_tick(self) -> None:
        for w in self._writers:
            w.end_tick()
