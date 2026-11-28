"""Node kinds that configuration may name.

Config picks implementations by key ("safety.emergency_brake"), never by
import path: the registry is an allowlist, and renaming a module does not
break configs.

    @register("safety.emergency_brake")
    @final
    @dataclass(frozen=True, slots=True)
    class EmergencyBrake(AbstractNode[State, Inputs, Outputs]): ...
"""

from collections.abc import Callable
from typing import Any

from larry.node import AbstractNode

type NodeClass = type[AbstractNode[Any, Any, Any]]

_KINDS: dict[str, NodeClass] = {}
FAKE_PREFIX = "fake."


def register[C: NodeClass](kind: str) -> Callable[[C], C]:
    def add(cls: C) -> C:
        if not issubclass(cls, AbstractNode):  # pyright: ignore[reportUnnecessaryIsInstance]  # runtime guard
            raise TypeError(f"{cls.__name__} must subclass AbstractNode")
        # Fakes are visible by name: "fake.*" kinds live in the `fakes` package
        # (outside larry), and only there. A grep of a config for "fake." finds them all.
        if kind.startswith(FAKE_PREFIX) != (cls.__module__.split(".")[0] == "fakes"):
            raise ValueError(f"node kind {kind!r} ({cls.__module__}): kinds start with {FAKE_PREFIX!r} exactly when defined in `fakes`")
        if kind in _KINDS and _KINDS[kind] is not cls:
            raise ValueError(f"node kind {kind!r} is registered twice ({_KINDS[kind].__name__}, {cls.__name__})")
        _KINDS[kind] = cls
        return cls

    return add


def kinds() -> dict[str, NodeClass]:
    """Registered kinds. Kinds register when their module is imported; the
    consumer imports the node packages it wants (larry.config imports the
    packages a config names, from an allowlist)."""
    return dict(_KINDS)
