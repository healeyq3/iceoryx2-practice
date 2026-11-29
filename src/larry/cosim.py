"""Lockstep across processes: an external runner owns time, each process owns some nodes
(docs/lockstep.md §6, docs/about-larry.md §7).

Two planes, kept apart:
- **Data** goes from node to node over the real links: iceoryx2 inside the
  mission unit, MAVLink over UDP between computers. Every link carries
  end-of-tick markers (larry.transports.tick), so a reader knows when it has all
  of tick k-1. The runner never sees data.
- **Time** goes from the runner to every process, over this module's control
  channel. The runner grants tick k with its time t_k, and waits until every
  process reports tick k done. That barrier keeps all processes on one tick
  (common time) and bounds how far a writer can run ahead of its readers.

Control channel: ZeroMQ, ROUTER at the runner, one DEALER per process.
ZMQ works across computers (tcp://), frames messages, tells the runner which
process sent what, and polls with a timeout. iceoryx2 is local to one host, so
it cannot carry time to another computer. Messages (multipart):

    process -> runner   [b"hello", name]          all ports of the process exist
    runner -> process   [b"tick", k, t]           tick k may start, at time t (int64 ns)
    process -> runner   [b"done", k]              tick k is written, markers included
    runner -> process   [b"stop"]
    process -> runner   [b"fail", text]           the process stops with an error

Failures never hang: every wait has a timeout, and the runner names the
process that died or stopped reporting.
"""

import struct
from collections.abc import Callable, Iterable, Iterator, Mapping, Sequence
from typing import Any, final, override

import zmq

from larry.runtime import AbstractTicks, Tick

_I64 = struct.Struct("<q")
_POLL_MS = 100  # how often the runner checks for dead processes while it waits

type Exited = Callable[[], Mapping[str, int]]
"""The processes that have exited, with their exit codes (the runner's view of its children)."""


class CosimError(RuntimeError):
    """A lockstep run across processes failed. The message names the process."""


def _never_exited() -> Mapping[str, int]:
    return {}


@final
class Runner:
    """The lockstep master: grants ticks, waits for every process, owns nothing else."""

    __slots__ = ("_ctx", "_sock", "endpoint", "_ids", "_timeout_s", "_start_timeout_s")

    def __init__(self, bind: str = "tcp://127.0.0.1:*", *, timeout_s: float = 10.0, start_timeout_s: float = 60.0) -> None:
        self._ctx: zmq.Context[Any] = zmq.Context()
        self._sock: zmq.Socket[bytes] = self._ctx.socket(zmq.ROUTER)
        self._sock.setsockopt(zmq.LINGER, 0)
        self._sock.bind(bind)
        self.endpoint = self._sock.getsockopt_string(zmq.LAST_ENDPOINT)
        self._ids: dict[str, bytes] = {}  # process name -> ZMQ identity
        self._timeout_s = timeout_s
        self._start_timeout_s = start_timeout_s

    def run(self, processes: Sequence[str], ticks: Iterable[Tick], exited: Exited = _never_exited) -> int:
        """Run `ticks` across `processes` (names). Returns the number of ticks run; raises CosimError."""
        self._wait(set(processes), b"hello", -1, self._start_timeout_s, exited)
        n = 0
        for k, t in ticks:
            for ident in self._ids.values():
                self._sock.send_multipart([ident, b"tick", _I64.pack(k), _I64.pack(t)])
            self._wait(set(processes), b"done", k, self._timeout_s, exited)
            n += 1
        for ident in self._ids.values():
            self._sock.send_multipart([ident, b"stop"])
        return n

    def _wait(self, pending: set[str], kind: bytes, k: int, timeout_s: float, exited: Exited) -> None:
        when = "at start" if kind == b"hello" else f"at tick {k}"
        waited_ms = 0
        while pending:
            if self._sock.poll(_POLL_MS):
                ident, what, *rest = self._sock.recv_multipart()
                name = self._name(ident, what, rest)
                if what == b"fail":
                    raise CosimError(f"process {name!r} failed {when}: {rest[0].decode()}")
                if what != kind or (kind == b"done" and _I64.unpack(rest[0])[0] != k):
                    raise CosimError(f"process {name!r} sent {what!r} {when}; expected {kind!r}")
                pending.discard(name)
                continue
            waited_ms += _POLL_MS
            if dead := {n: c for n, c in exited().items() if n in pending}:
                raise CosimError(f"{when}: processes exited without reporting: {dead} (name: exit code)")
            if waited_ms >= timeout_s * 1000:
                raise CosimError(f"{when}: no report within {timeout_s} s from {sorted(pending)}")

    def _name(self, ident: bytes, what: bytes, rest: list[bytes]) -> str:
        if what == b"hello":
            name = rest[0].decode()
            self._ids[name] = ident
            return name
        for name, i in self._ids.items():
            if i == ident:
                return name
        raise CosimError(f"a process that never said hello sent {what!r}")

    def close(self) -> None:
        self._sock.close(linger=0)
        self._ctx.term()


@final
class GrantedTicks(AbstractTicks):
    """A process's tick source: the ticks the runner grants (the process side of the channel)."""

    __slots__ = ("_ctx", "_sock", "name", "_timeout_s", "_start_timeout_s", "_first")

    def __init__(self, endpoint: str, name: str, *, timeout_s: float = 20.0, start_timeout_s: float = 60.0) -> None:
        self._ctx: zmq.Context[Any] = zmq.Context()
        self._sock: zmq.Socket[bytes] = self._ctx.socket(zmq.DEALER)
        self._sock.setsockopt(zmq.LINGER, 1000)  # a last `fail` or `done` still reaches the runner
        self._sock.connect(endpoint)
        self.name = name
        self._timeout_s = timeout_s  # longer than the runner's, so the runner reports first
        self._start_timeout_s = start_timeout_s
        self._first: list[bytes] | None = None

    def _recv(self, timeout_s: float) -> list[bytes]:
        if not self._sock.poll(int(timeout_s * 1000)):
            raise TimeoutError(f"{self.name}: no word from the runner within {timeout_s} s")
        return self._sock.recv_multipart()

    @override
    def start(self) -> None:
        """Say hello, and return with the first grant: then every process has its ports."""
        self._sock.send_multipart([b"hello", self.name.encode()])
        self._first = self._recv(self._start_timeout_s)

    @override
    def __iter__(self) -> Iterator[Tick]:
        if self._first is None:
            raise RuntimeError("call start() first")
        msg = self._first
        while msg[0] != b"stop":
            k, t = int(_I64.unpack(msg[1])[0]), int(_I64.unpack(msg[2])[0])
            yield k, t
            self._sock.send_multipart([b"done", _I64.pack(k)])
            msg = self._recv(self._timeout_s)

    def fail(self, text: str) -> None:
        self._sock.send_multipart([b"fail", text.encode()])

    def close(self) -> None:
        self._sock.close()
        self._ctx.term()
