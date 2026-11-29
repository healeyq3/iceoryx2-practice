"""Base class of every payload. The payload classes themselves are generated
from idl/larry.idl into larry.messages (see docs/idl.md)."""

import ctypes
from typing import Any


class Message(ctypes.Structure):
    """Value equality, a readable repr, owned copies, and the iceoryx2 type name.

    ctypes structures compare by identity by default. Messages compare by their
    bytes, which is what bit-for-bit replay checks need.
    """

    def __eq__(self, other: object) -> bool:
        return type(other) is type(self) and bytes(self) == bytes(other)  # pyright: ignore[reportArgumentType]

    __hash__ = None  # pyright: ignore[reportAssignmentType]  # mutable: not hashable

    def __repr__(self) -> str:
        enums: dict[str, Any] = getattr(type(self), "ENUMS", {})
        fields = ", ".join(f"{name}={_show(getattr(self, name), enums.get(name))}" for name, *_ in self._fields_)
        return f"{type(self).__name__}({fields})"

    __str__ = __repr__

    def copy(self) -> "Message":
        """An owned copy (no shared-memory lifetime attached)."""
        return type(self).from_buffer_copy(self)

    @classmethod
    def type_name(cls) -> str:
        """The name iceoryx2 uses to match payload types across processes and
        languages (iceoryx2.type_name.get_type_name calls this). Generated
        messages use their IDL scoped name, e.g. "larry::Distance"."""
        name: Any = getattr(cls, "IDL_NAME", cls.__name__)
        return str(name)


def _show(value: object, enum: Any = None) -> str:
    """`enum`: the IntEnum of an enum-typed field; its member name is shown (unknown values as ints)."""
    if enum is not None and isinstance(value, int) and value in enum._value2member_map_:
        return enum(value).name
    if isinstance(value, float):
        return f"{value:.3f}"
    if isinstance(value, ctypes.Array):
        return "[" + ", ".join(_show(v) for v in value) + "]"  # pyright: ignore[reportUnknownVariableType, reportUnknownArgumentType]
    return repr(value)
