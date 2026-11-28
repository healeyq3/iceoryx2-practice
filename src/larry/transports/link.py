"""Transport combinators for links (docs/bridges.md).

- `Routed`: link services go to one transport (UDP), the rest to another
  (iceoryx2). A bridge node then has ports on both, and never knows it.
- `Lossy`: a seeded lossy-link emulator (about-larry.md §7). Each write to a
  lossy service is dropped with probability `loss`, from a generator seeded by
  (seed, service). A service has one writer, so in lockstep the writes, and
  therefore the drops, come in the same order on every run: loss is reproducible.

Both forward TickSync (larry.runtime) to the transports they wrap.
"""

import random
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any, final, override

from larry.message import Message
from larry.ports import (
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
from larry.runtime import TickSync


@dataclass(frozen=True, slots=True)
class Loss:
    probability: float
    seed: int = 0

    def __post_init__(self) -> None:
        if not 0.0 <= self.probability <= 1.0:
            raise ValueError(f"loss probability must be in [0, 1], got {self.probability}")


def _sync(transports: list[AbstractTransport]) -> list[TickSync]:
    return [t for t in transports if isinstance(t, TickSync)]


@final
class _LossyWriter[T: Message](AbstractStreamWriter[T]):
    __slots__ = ("_inner", "_rng", "_p", "dropped")

    def __init__(self, inner: AbstractStreamWriter[T], loss: Loss, service: str) -> None:
        self._inner = inner
        self._rng = random.Random(f"{loss.seed}/{service}")  # str seeds are stable across runs
        self._p = loss.probability
        self.dropped = 0

    @override
    def write(self, msg: T) -> None:
        if self._rng.random() < self._p:
            self.dropped += 1
            return
        self._inner.write(msg)


@final
class Lossy(AbstractTransport):
    __slots__ = ("_inner", "_losses")

    def __init__(self, inner: AbstractTransport, losses: Mapping[str, Loss]) -> None:
        self._inner = inner
        self._losses = dict(losses)

    @override
    def stream_reader[T: Message](self, port: StreamIn[T]) -> AbstractStreamReader[T]:
        return self._inner.stream_reader(port)

    @override
    def stream_writer[T: Message](self, port: StreamOut[T]) -> AbstractStreamWriter[T]:
        writer = self._inner.stream_writer(port)
        loss = self._losses.get(port.service)
        return writer if loss is None or loss.probability == 0.0 else _LossyWriter(writer, loss, port.service)

    @override
    def event_reader(self, port: EventIn[Any]) -> AbstractEventReader:
        return self._inner.event_reader(port)

    @override
    def event_writer(self, port: EventOut[Any]) -> AbstractEventWriter:
        return self._inner.event_writer(port)

    def ready(self) -> None:
        for t in _sync([self._inner]):
            t.ready()

    def end_tick(self) -> None:
        for t in _sync([self._inner]):
            t.end_tick()


@final
class Routed(AbstractTransport):
    __slots__ = ("_default", "_routes")

    def __init__(self, default: AbstractTransport, routes: Mapping[str, AbstractTransport]) -> None:
        self._default = default
        self._routes = dict(routes)

    def _for(self, service: str) -> AbstractTransport:
        return self._routes.get(service, self._default)

    @override
    def stream_reader[T: Message](self, port: StreamIn[T]) -> AbstractStreamReader[T]:
        return self._for(port.service).stream_reader(port)

    @override
    def stream_writer[T: Message](self, port: StreamOut[T]) -> AbstractStreamWriter[T]:
        return self._for(port.service).stream_writer(port)

    @override
    def event_reader(self, port: EventIn[Any]) -> AbstractEventReader:
        return self._for(port.service).event_reader(port)

    @override
    def event_writer(self, port: EventOut[Any]) -> AbstractEventWriter:
        return self._for(port.service).event_writer(port)

    def _all(self) -> list[AbstractTransport]:
        unique: dict[int, AbstractTransport] = {id(self._default): self._default}
        unique.update({id(t): t for t in self._routes.values()})
        return list(unique.values())

    def ready(self) -> None:
        for t in _sync(self._all()):
            t.ready()

    def end_tick(self) -> None:
        for t in _sync(self._all()):
            t.end_tick()
