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

from larry.core.node import AbstractNode

type NodeClass = type[AbstractNode[Any, Any, Any]]

_KINDS: dict[str, NodeClass] = {}
"""Kind key -> node class. Filled by `register` at import time."""


def register[C: NodeClass](kind: str) -> Callable[[C], C]:
    """Class decorator: make the node class available to configs under the key `kind`.

    Use it on every node class (see the module docstring). Raises TypeError if
    the class is not a node, and ValueError if another class has this key.
    """
    def add(cls: C) -> C:
        if not issubclass(cls, AbstractNode):  # pyright: ignore[reportUnnecessaryIsInstance]  # runtime guard
            raise TypeError(f"{cls.__name__} must subclass AbstractNode")
        if kind in _KINDS and _KINDS[kind] is not cls:
            raise ValueError(f"node kind {kind!r} is registered twice ({_KINDS[kind].__name__}, {cls.__name__})")
        _KINDS[kind] = cls
        return cls

    return add


def kinds() -> dict[str, NodeClass]:
    """Registered kinds. Kinds register when their module is imported; the
    consumer imports the node packages it wants (larry.system.config imports larry.nodes)."""
    return dict(_KINDS)
