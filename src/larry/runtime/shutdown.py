"""Process shutdown: SIGINT/SIGTERM become a flag plus a wakeup (`Shutdown`).

Process lifecycle, not time: only the real-time processes use it
(larry.runtime.proc, larry.runtime.udp). Sim processes are stopped by the conductor.
"""

import os
import signal
from types import FrameType
from typing import final


@final
class Shutdown:
    """The process's shutdown request: SIGINT/SIGTERM become a flag plus a wakeup.

    One per process. The node process (`larry.runtime.proc`) creates and installs
    it in real-time mode, and so does the UDP link adapter (`larry.runtime.udp`).
    The real-time loop (`larry.runtime.realtime`) checks `requested` between
    steps; the WaitSet also watches `fileno()`.

    Uses the self-pipe trick: the signal handler writes one byte to a pipe, and
    the WaitSet watches that pipe (`fileno()`). So a wait ends immediately on
    Ctrl+C, without raising inside the logic mid-step. Shutdown is only
    observed between steps.

    Create nodes with `iox2.SignalHandlingMode.Disabled` so iceoryx2 does not
    also consume the signal (its flag is read-and-clear: one owner only).
    """

    __slots__ = ("_r", "_w", "_requested")

    def __init__(self) -> None:
        self._r, self._w = os.pipe()
        os.set_blocking(self._w, False)
        self._requested = False

    def install(self) -> "Shutdown":
        """Install the handlers. Call from the main thread."""
        signal.signal(signal.SIGINT, self._on_signal)
        signal.signal(signal.SIGTERM, self._on_signal)
        return self

    def request(self) -> None:
        """Request shutdown programmatically (also used by the signal handler)."""
        self._requested = True
        try:
            os.write(self._w, b"x")
        except BlockingIOError:
            pass  # pipe already holds a wakeup byte

    @property
    def requested(self) -> bool:
        """True after a signal or a `request()`. Never resets."""
        return self._requested

    def fileno(self) -> int:
        """Readable when shutdown is requested (attach it to a WaitSet or select)."""
        return self._r

    def _on_signal(self, _signum: int, _frame: FrameType | None, /) -> None:
        self.request()
