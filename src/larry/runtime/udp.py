"""The UDP link adapter: one end of a MAVLink link to another computer (roadmap step 14).

    python -m larry.runtime.udp NAME --resolved build/x.json --prefix larry/123

One process per `[links.NAME]` (larry.system.graph.Link), started by the
launcher in real time only. It is not a node: it does I/O, and it has no
triggers or state that replay needs. The bridges record the frames they read
and write, so a recorded run still replays exactly without it.

    tx stream (a bridge writes it)  --->  one datagram per frame  --->  peer
    rx stream (external)            <---  split_frames(datagram)  <---  peer

It sleeps in one WaitSet over the tx stream, the socket and the shutdown fd.
A received frame is stamped with the receive time (the monotonic clock, as in
the real-time loop). A frame that cannot be sent (the peer is down) is dropped:
the link is lossy by design (R-I-02), and the bridges retry what matters.
"""

import argparse
import socket
from dataclasses import dataclass
from pathlib import Path
from typing import final

from larry.core.clock import MonotonicClock
from larry.mavlink.codec import LINK_DEPTH, MAX_FRAME, frame_bytes, split_frames, to_frame
from larry.messages import MavlinkFrame
from larry.runtime.shutdown import Shutdown
from larry.runtime.transport import AbstractStreamReader, AbstractStreamWriter, AbstractWaiter
from larry.runtime.transports.iox import IoxTransport
from larry.system.config import load_artifact
from larry.system.graph import Link

UDP = "udp"
"""The waiter's name for the socket."""
MAX_DATAGRAM = 65_535
"""The largest UDP datagram: a receive never truncates one."""


@final
@dataclass(slots=True)
class LinkStats:
    """What `run_link` reports when it returns."""

    sent: int = 0
    """Frames sent to the peer."""
    received: int = 0
    """Frames received from the peer and written to rx."""
    send_failed: int = 0
    """Frames the OS refused to send (the peer unreachable): dropped."""
    foreign: int = 0
    """Datagrams from an address other than the peer: dropped."""


def open_socket(link: Link) -> socket.socket:
    """A non-blocking UDP socket bound to `link.bind`."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(link.bind)
    sock.setblocking(False)
    return sock


def run_link(
    link: Link,
    sock: socket.socket,
    tx: AbstractStreamReader[MavlinkFrame],
    rx: AbstractStreamWriter[MavlinkFrame],
    waiter: AbstractWaiter,
    clock: MonotonicClock,
    shutdown: Shutdown,
) -> LinkStats:
    """Move frames between the tx/rx streams and the socket until shutdown.

    `waiter` must wake on the tx stream's service and on the socket (named `UDP`).
    """
    stats = LinkStats()
    peer = (socket.gethostbyname(link.peer[0]), link.peer[1])
    while not shutdown.requested:
        notified = waiter.wait(None)
        if link.tx in notified:
            for frame in tx.take():
                try:
                    _ = sock.sendto(frame_bytes(frame), peer)
                    stats.sent += 1
                except OSError:
                    stats.send_failed += 1
        if UDP in notified:
            # Drain: the WaitSet reports the socket readable once for any number of datagrams.
            while True:
                try:
                    data, source = sock.recvfrom(MAX_DATAGRAM)
                except BlockingIOError:
                    break
                except OSError:  # e.g. ECONNREFUSED from an earlier send to a closed port
                    continue
                if source != peer:
                    stats.foreign += 1
                    continue
                t_ns = clock.now_ns()
                for frame in split_frames(data):
                    if len(frame) <= MAX_FRAME:
                        rx.write(t_ns, to_frame(frame, t_ns))
                        stats.received += 1
    return stats


def main() -> None:
    """Load the artifact, open the link's streams and socket, then run until SIGINT/SIGTERM."""
    parser = argparse.ArgumentParser(description="Run one UDP link adapter.")
    parser.add_argument("name")
    parser.add_argument("--resolved", type=Path, required=True)
    parser.add_argument("--prefix", required=True, help="iceoryx2 service name prefix (from the launcher)")
    args = parser.parse_args()

    graph = load_artifact(args.resolved).graph
    link = next((ln for ln in graph.links if ln.name == args.name), None)
    if link is None:
        raise SystemExit(f"no link {args.name!r}; links: {[ln.name for ln in graph.links]}")
    shutdown = Shutdown().install()
    transport = IoxTransport(f"link-{link.name}", args.prefix)
    tx = transport.stream_reader(link.tx, MavlinkFrame, LINK_DEPTH)
    rx = transport.stream_writer(link.rx, MavlinkFrame)
    with open_socket(link) as sock:
        waiter = transport.waiter([(link.tx, "data")], shutdown.fileno(), {UDP: sock.fileno()})
        stats = run_link(link, sock, tx, rx, waiter, MonotonicClock(), shutdown)
    print(
        f"link {link.name}: {stats.sent} sent, {stats.received} received, {stats.send_failed} send failures, {stats.foreign} foreign datagrams",
        flush=True,
    )


if __name__ == "__main__":
    main()
