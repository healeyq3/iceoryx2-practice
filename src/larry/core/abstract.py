"""Base for abstract classes (the abstract/final pattern).

Every class in a hierarchy is either abstract (`AbstractXxx`, never
instantiated) or final (`@typing.final`, never subclassed). Only abstract
methods and abstract attributes are overridden.

`Module` adds `__check_init__`: after `__init__`, every class in the MRO that
defines `__check_init__` gets it called, without `super()`, and a subclass
`__init__` (dataclass-generated or not) can never skip it. Use it to validate,
never to assign. (`__post_init__` on a base is silently skipped when a subclass
defines its own `__init__`.)
"""

import abc
from typing import Any, override


class CheckInitMeta(abc.ABCMeta):
    """The metaclass of `Module`: runs every `__check_init__` in the MRO after `__init__`."""

    @override
    def __call__[T](cls: type[T], *args: Any, **kwargs: Any) -> T:
        """Create the instance, then call each class's own `__check_init__` on it.

        Typed `type[T] -> T` on purpose: a metaclass `__call__` that returns the
        class's own instance type tells the type checker to use the class's
        `__init__` signature. Returning `Any` would make every constructed
        Module `Any` and hide wrong constructor arguments.
        """
        instance: T = super().__call__(*args, **kwargs)  # pyright: ignore[reportAny]  # type.__call__ is untyped
        for klass in type(instance).__mro__:
            if "__check_init__" in klass.__dict__:
                klass.__dict__["__check_init__"](instance)
        return instance


class Module(abc.ABC, metaclass=CheckInitMeta):
    """Subclass this instead of abc.ABC to get `__check_init__`."""

    __slots__ = ()
