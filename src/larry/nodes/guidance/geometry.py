"""2D helpers for the local frame (x north/forward, y east/right; m, m/s)."""

import math
from collections.abc import Sequence

type Vec = tuple[float, float]


def vec(xs: Sequence[float]) -> Vec:
    """A message's float[2] as a tuple."""
    return (float(xs[0]), float(xs[1]))


def distance(a: Vec, b: Vec) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def norm(v: Vec) -> float:
    return math.hypot(v[0], v[1])


def clamp_norm(v: Vec, limit: float) -> Vec:
    n = norm(v)
    return v if n <= limit else (v[0] * limit / n, v[1] * limit / n)
