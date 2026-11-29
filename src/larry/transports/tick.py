"""End-of-tick markers: the receiver's bookkeeping, shared by every lockstep transport.

Lockstep needs exact inputs (docs/lockstep.md §2, condition 2): at tick k a
reader gets every item written at ticks ≤ k-1, and nothing written later. A
transport that delivers asynchronously, or a writer in another process that is
already at tick k, can put tick-k items in the reader's queue before the reader
takes tick k. So every item carries the writer's tick index, and the writer
sends an end-of-tick marker after each tick, also when it wrote nothing
(docs/about-larry.md §7).

`TickGate` is pure bookkeeping, without I/O: the transport feeds it what came
off the wire (`data`, `end`), waits until it is `complete`, and then takes the
`release`d items. Transports that use it: ZMQ (larry.transports.zeromq),
iceoryx2 across processes (larry.transports.iox.IoxLockstepTransport), and UDP
links (larry.transports.udp.LockstepUdpLink).
"""

from typing import final


class LockstepError(RuntimeError):
    """A lockstep invariant broke: lost markers or data out of order. Never silent."""


@final
class TickGate[P]:
    """One reader's view of one writer. The k-th `release` (k = 0, 1, ...) returns
    the items of ticks ≤ k-1. Ticks are the writer's, counted from 0."""

    __slots__ = ("where", "_pending", "_ended", "_takes")

    def __init__(self, where: str) -> None:
        self.where = where  # for error messages: the service or link
        self._pending: list[tuple[int, P]] = []
        self._ended = -1  # the last tick whose end-of-tick marker arrived
        self._takes = 0

    @property
    def need(self) -> int:
        """The tick whose marker the next `release` needs."""
        return self._takes - 1

    @property
    def ended(self) -> int:
        return self._ended

    @property
    def complete(self) -> bool:
        return self._ended >= self.need

    def data(self, tick: int, item: P) -> None:
        if tick <= self._ended:
            raise LockstepError(f"{self.where}: data for tick {tick} after its end-of-tick marker")
        self._pending.append((tick, item))

    def end(self, tick: int) -> None:
        if tick != self._ended + 1:
            raise LockstepError(
                f"{self.where}: end-of-tick {tick} follows end-of-tick {self._ended}; markers were lost "
                "(a reader buffer overflowed, or the link is not reliable)"
            )
        self._ended = tick

    def release(self) -> list[P]:
        """The items of ticks ≤ `need`, oldest first. Call once per tick."""
        need = self.need
        out = [p for s, p in self._pending if s <= need]
        self._pending = [(s, p) for s, p in self._pending if s > need]
        self._takes += 1
        return out
