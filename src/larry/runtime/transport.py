"""The transport interface: one node's connection to the messaging system.

Only the runner (larry.runtime.runner) and the real-time loop (larry.runtime.realtime) see this.
Nodes never do. Implementations: larry.runtime.transports.memory (tests, in-process
sim) and larry.runtime.transports.iox (iceoryx2).

Every endpoint is for one port of one node. Writers stamp each write with the
step's time t. After a write, a writer notifies the service's readers (a
no-op where nobody waits, as in sim).

Endpoints return owned copies: nothing depends on transport buffer lifetimes.
"""

import abc
from dataclasses import dataclass
from typing import final

from larry.core.abstract import Module
from larry.core.clock import Duration, Time
from larry.core.message import Message
from larry.core.ports import Incoming, RequestId, Response

# --- endpoints ----------------------------------------------------------------------------


class AbstractStreamReader[T: Message](Module, abc.ABC):
    """The reading end of a Stream input port (a subscriber with a buffer of `depth` messages)."""

    __slots__ = ()

    @abc.abstractmethod
    def take(self) -> tuple[T, ...]:
        """The messages written since the last take (oldest first, at most `depth`)."""


class AbstractStreamWriter[T: Message](Module, abc.ABC):
    """The writing end of a Stream output port."""

    __slots__ = ()

    @abc.abstractmethod
    def write(self, t: Time, msg: T) -> None:
        """Send one message, stamped t, and notify the readers."""


@final
@dataclass(frozen=True, slots=True)
class Stored[T: Message]:
    """A State value as stored: the value, its write time, and the write count (1, 2, ...)."""

    value: T
    t: Time
    seq: int


class AbstractStateReader[T: Message](Module, abc.ABC):
    """The reading end of a State input port (one shared value; reading does not consume it)."""

    __slots__ = ()

    @abc.abstractmethod
    def read(self) -> Stored[T] | None:
        """The latest value, or None if it was never written."""


class AbstractStateWriter[T: Message](Module, abc.ABC):
    """The writing end of a State output port."""

    __slots__ = ()

    @abc.abstractmethod
    def write(self, t: Time, value: T) -> None:
        """Replace the stored value (stamped t, write count + 1) and notify the readers."""


class AbstractEventReader(Module, abc.ABC):
    """The reading end of an Event input port: ids only, no payload."""

    __slots__ = ()

    @abc.abstractmethod
    def take(self) -> frozenset[int]:
        """The distinct ids written since the last take."""


class AbstractEventWriter(Module, abc.ABC):
    """The writing end of an Event output port (many writers can share one service)."""

    __slots__ = ()

    @abc.abstractmethod
    def write(self, t: Time, ids: frozenset[int]) -> None:
        """Signal each id. `t` is the step time; events carry no stamp, so implementations may ignore it."""


class AbstractServer[Q: Message, R: Message](Module, abc.ABC):
    """The server end of a Request port (RequestIn + ReplyOut on one node): one server, many clients."""

    __slots__ = ()

    @abc.abstractmethod
    def take(self) -> tuple[Incoming[Q], ...]:
        """The requests received since the last take, sorted by id."""

    @abc.abstractmethod
    def reply(self, t: Time, to: RequestId, response: R) -> None:
        """Answer a request from the latest take. Each request is answered exactly once."""


class AbstractClient[Q: Message, R: Message](Module, abc.ABC):
    """The client end of a Request port (RequestOut + ReplyIn on one node)."""

    __slots__ = ()

    @abc.abstractmethod
    def send(self, t: Time, seq: int, request: Q) -> None:
        """Send one request, stamped t. `seq` is the node's own number; the reply carries it back."""

    @abc.abstractmethod
    def take(self) -> tuple[Response[R], ...]:
        """The replies received since the last take, sorted by seq."""


# --- the transport -------------------------------------------------------------------------


class AbstractTransport(Module, abc.ABC):
    """Makes the endpoints of one node. `service` is the service name from the graph."""

    __slots__ = ()

    # One factory per endpoint kind. The runner calls each once per port, at construction.

    @abc.abstractmethod
    def stream_reader[T: Message](self, service: str, type_: type[T], depth: int) -> AbstractStreamReader[T]: ...

    @abc.abstractmethod
    def stream_writer[T: Message](self, service: str, type_: type[T]) -> AbstractStreamWriter[T]: ...

    @abc.abstractmethod
    def state_reader[T: Message](self, service: str, type_: type[T]) -> AbstractStateReader[T]: ...

    @abc.abstractmethod
    def state_writer[T: Message](self, service: str, type_: type[T]) -> AbstractStateWriter[T]: ...

    @abc.abstractmethod
    def event_reader(self, service: str) -> AbstractEventReader: ...

    @abc.abstractmethod
    def event_writer(self, service: str) -> AbstractEventWriter: ...

    @abc.abstractmethod
    def server[Q: Message, R: Message](self, service: str, request: type[Q], reply: type[R]) -> AbstractServer[Q, R]: ...

    @abc.abstractmethod
    def client[Q: Message, R: Message](self, service: str, request: type[Q], reply: type[R]) -> AbstractClient[Q, R]: ...


class AbstractWaiter(Module, abc.ABC):
    """Real time only: sleep until an input is notified, the timeout passes, or shutdown.

    The transport that can wait (iceoryx2) makes one for the services a node's
    triggers watch. The memory transport has none: it is for sim only.
    """

    __slots__ = ()

    @abc.abstractmethod
    def wait(self, timeout: Duration | None) -> frozenset[str]:
        """Block; return the watched services that were notified (empty: timeout or shutdown)."""
