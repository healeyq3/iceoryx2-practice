"""Node kinds that configuration may name.

Config picks implementations by key ("safety.emergency_brake"), never by
import path: the registry is an allowlist, and renaming a module does not
break configs.

    @register("safety.emergency_brake")
    @dataclass(frozen=True)
    class EmergencyBrake: ...
"""

from collections.abc import Callable

_KINDS: dict[str, type] = {}


def register[C: type](kind: str) -> Callable[[C], C]:
    def add(cls: C) -> C:
        if kind in _KINDS and _KINDS[kind] is not cls:
            raise ValueError(f"node kind {kind!r} is registered twice ({_KINDS[kind].__name__}, {cls.__name__})")
        _KINDS[kind] = cls
        return cls

    return add


def kinds() -> dict[str, type]:
    """Registered kinds. Kinds register when their module is imported; the
    consumer imports the node packages it wants (larry.config imports larry.nodes)."""
    return dict(_KINDS)
