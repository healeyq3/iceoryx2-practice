"""The transport interface: one node's connection to the messaging system.

Only the runner (larry.runtime.runner) and the real-time loop (larry.runtime.realtime) see this.
Nodes never do. Implementations: larry.runtime.transports.memory (tests, in-process
sim) and larry.runtime.transports.iox (iceoryx2).

Every endpoint is for one port of one node. Writers stamp each write with the
step's time t_ns. After a write, a writer notifies the service's readers (a
no-op where nobody waits, as in sim).

Endpoints return owned copies: nothing depends on transport buffer lifetimes.
"""

import abc
from dataclasses import dataclass
from typing import final

from larry.core.abstract import Module
from larry.core.message import Message
from larry.core.ports import Incoming, RequestId, Response

# --- endpoints ----------------------------------------------------------------------------


class AbstractStreamReader[M: Message](Module, abc.ABC):
    """The reading end of a Stream input port (a subscriber with a buffer of `depth` messages)."""

    __slots__ = ()

    @abc.abstractmethod
    def take(self) -> tuple[M, ...]:
        """The messages written since the last take (oldest first, at most `depth`)."""


class AbstractStreamWriter[M: Message](Module, abc.ABC):
    """The writing end of a Stream output port."""

    __slots__ = ()

    @abc.abstractmethod
    def write(self, t_ns: int, msg: M) -> None:
        """Send one message, stamped t_ns, and notify the readers."""


@final
@dataclass(frozen=True, slots=True)
class Stored[M: Message]:
    """A State value as stored: the value, its write time, and the write count (1, 2, ...)."""

    value: M
    t_ns: int
    seq: int


class AbstractStateReader[M: Message](Module, abc.ABC):
    """The reading end of a State input port (one shared value; reading does not consume it)."""

    __slots__ = ()

    @abc.abstractmethod
    def read(self) -> Stored[M] | None:
        """The latest value, or None if it was never written."""


class AbstractStateWriter[M: Message](Module, abc.ABC):
    """The writing end of a State output port."""

    __slots__ = ()

    @abc.abstractmethod
    def write(self, t_ns: int, value: M) -> None:
        """Replace the stored value (stamped t_ns, write count + 1) and notify the readers."""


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
    def write(self, t_ns: int, ids: frozenset[int]) -> None:
        """Signal each id. `t_ns` is the step time; events carry no stamp, so implementations may ignore it."""


class AbstractServer[Q: Message, R: Message](Module, abc.ABC):
    """The server end of a Request port (RequestIn + ReplyOut on one node): one server, many clients."""

    __slots__ = ()

    @abc.abstractmethod
    def take(self) -> tuple[Incoming[Q], ...]:
        """The requests received since the last take, sorted by id."""

    @abc.abstractmethod
    def reply(self, t_ns: int, to: RequestId, response: R) -> None:
        """Answer a request from the latest take. Each request is answered exactly once."""


class AbstractClient[Q: Message, R: Message](Module, abc.ABC):
    """The client end of a Request port (RequestOut + ReplyIn on one node)."""

    __slots__ = ()

    @abc.abstractmethod
    def send(self, t_ns: int, seq: int, request: Q) -> None:
        """Send one request, stamped t_ns. `seq` is the node's own number; the reply carries it back."""

    @abc.abstractmethod
    def take(self) -> tuple[Response[R], ...]:
        """The replies received since the last take, sorted by seq."""


# --- the transport -------------------------------------------------------------------------


class AbstractTransport(Module, abc.ABC):
    """Makes the endpoints of one node. `service` is the service name from the graph."""

    __slots__ = ()

    # One factory per endpoint kind. The runner calls each once per port, at construction.

    @abc.abstractmethod
    def stream_reader[M: Message](self, service: str, type_: type[M], depth: int) -> AbstractStreamReader[M]: ...

    @abc.abstractmethod
    def stream_writer[M: Message](self, service: str, type_: type[M]) -> AbstractStreamWriter[M]: ...

    @abc.abstractmethod
    def state_reader[M: Message](self, service: str, type_: type[M]) -> AbstractStateReader[M]: ...

    @abc.abstractmethod
    def state_writer[M: Message](self, service: str, type_: type[M]) -> AbstractStateWriter[M]: ...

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
    def wait(self, timeout_ns: int | None) -> frozenset[str]:
        """Block up to `timeout_ns` (None: no limit); return the watched services that were notified (empty: timeout or shutdown)."""
