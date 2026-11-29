"""Seeded noise as a pure function of (seed, stream, time, index).

There is no generator state to carry through `step`, and the same arguments
give the same sample in every run, process, and transport.
"""

import random

from larry.core.clock import Time


def rng(seed: int, stream: int, t: Time, index: int = 0) -> random.Random:
    """A fresh generator for one (seed, stream, time, index).

    `seed` is the run's seed (a config param). `stream` separates independent
    noise sources (each module names its stream ids). `t` is the time (ns).
    `index` separates draws at one time.
    """
    return random.Random(((seed * 1_000_003 + stream) * 1_000_000_007 + t) * 1_009 + index)
