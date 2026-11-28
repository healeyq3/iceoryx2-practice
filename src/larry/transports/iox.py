"""iceoryx2 transport: zero-copy shared memory between processes on one host.

The only module (with larry.tutorial) that imports iceoryx2. Maps larry.ports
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

from typing import Any

import iceoryx2 as iox2

from larry.messages import Message
from larry.ports import MAX_DEPTH, EventIn, EventOut, StreamIn, StreamOut


class _StreamReader[T: Message]:
    def __init__(self, subscriber: iox2.Subscriber, payload_type: type[T]) -> None:
        self._subscriber = subscriber
        self._type = payload_type

    def take(self) -> tuple[T, ...]:
        out: list[T] = []
        while (sample := self._subscriber.receive()) is not None:
            # Copy out of shared memory; the sample is released when it goes away.
            out.append(self._type.from_buffer_copy(sample.payload().contents))
        return tuple(out)


class _StreamWriter[T: Message]:
    def __init__(self, publisher: iox2.Publisher) -> None:
        self._publisher = publisher

    def write(self, msg: T) -> None:
        self._publisher.send_copy(msg)


class _EventReader:
    def __init__(self, listener: iox2.Listener) -> None:
        self._listener = listener

    def take(self) -> tuple[int, ...]:
        return tuple(sorted({a.id.as_value for a in self._listener.try_wait()}))


class _EventWriter:
    def __init__(self, notifier: iox2.Notifier) -> None:
        self._notifier = notifier

    def write(self, event_id: int) -> None:
        self._notifier.notify_with_custom_event_id(iox2.EventId.new(event_id))


class IoxTransport:
    """One iceoryx2 node. Use ServiceType.Local for in-process tests."""

    def __init__(self, node_name: str, service_type: iox2.ServiceType = iox2.ServiceType.Ipc) -> None:
        self.node_name = node_name
        self._node = (
            iox2.NodeBuilder.new()
            .name(iox2.NodeName.new(node_name))
            .signal_handling_mode(iox2.SignalHandlingMode.Disabled)  # larry.clock.Shutdown owns signals
            .create(service_type)
        )

    def _pubsub(self, service: str, payload_type: type[Message]) -> iox2.PortFactoryPublishSubscribe:
        return (
            self._node.service_builder(iox2.ServiceName.new(service))
            .publish_subscribe(payload_type)
            .subscriber_max_buffer_size(MAX_DEPTH)
            .enable_safe_overflow(True)
            .open_or_create()
        )

    def _event(self, service: str) -> iox2.PortFactoryEvent:
        return self._node.service_builder(iox2.ServiceName.new(service)).event().open_or_create()

    def stream_reader[T: Message](self, port: StreamIn[T]) -> _StreamReader[T]:
        subscriber = self._pubsub(port.service, port.type).subscriber_builder().buffer_size(port.depth).create()
        return _StreamReader(subscriber, port.type)

    def stream_writer[T: Message](self, port: StreamOut[T]) -> _StreamWriter[T]:
        return _StreamWriter(self._pubsub(port.service, port.type).publisher_builder().create())

    def event_reader(self, port: EventIn[Any]) -> _EventReader:
        return _EventReader(self._event(port.service).listener_builder().create())

    def event_writer(self, port: EventOut[Any]) -> _EventWriter:
        return _EventWriter(self._event(port.service).notifier_builder().create())
