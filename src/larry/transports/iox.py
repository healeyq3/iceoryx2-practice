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
"""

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
