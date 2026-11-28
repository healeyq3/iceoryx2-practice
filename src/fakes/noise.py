"""Seeded noise as a pure function of (seed, stream, time).

There is no generator state to carry through `step`, and the same (seed, t)
gives the same sample in every run, process, and transport.
"""

import random

from larry.clock import Time


def rng(seed: int, stream: int, t: Time) -> random.Random:
    """A fresh generator for one (seed, stream, tick). `stream` separates
    independent noise sources that share a seed."""
    return random.Random((seed * 1_000_003 + stream) * 1_000_000_007 + t)
