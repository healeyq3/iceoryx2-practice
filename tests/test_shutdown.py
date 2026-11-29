"""Process shutdown (larry.runtime.shutdown)."""

import select

from larry.runtime.shutdown import Shutdown


def test_a_request_makes_the_fd_readable_and_stays_requested() -> None:
    shutdown = Shutdown()
    assert select.select([shutdown.fileno()], [], [], 0)[0] == [] and not shutdown.requested
    shutdown.request()
    assert select.select([shutdown.fileno()], [], [], 0)[0] == [shutdown.fileno()]
    shutdown.request()  # a second request does not block on the full pipe
    assert shutdown.requested
