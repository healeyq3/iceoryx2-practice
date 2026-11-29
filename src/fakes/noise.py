"""Seeded noise as a pure function of (seed, stream, time, index).

There is no generator state to carry through `step`, and the same arguments
give the same sample in every run, process, and transport.
"""

import random



def rng(seed: int, stream: int, t_ns: int, index: int = 0) -> random.Random:
    """A fresh generator for one (seed, stream, time, index).

    `seed` is the run's seed (a config param). `stream` separates independent
    noise sources (each module names its stream ids). `t_ns` is the time (ns).
    `index` separates draws at one time.
    """
    return random.Random(((seed * 1_000_003 + stream) * 1_000_000_007 + t_ns) * 1_009 + index)
