"""Base class of every payload. The payload classes themselves are generated
from idl/larry.idl into larry.messages (see docs/idl.md)."""

import ctypes
from typing import ClassVar, Self, override


class Message(ctypes.Structure):
    """Value equality, a readable repr, owned copies, and the iceoryx2 type name.

    ctypes structures compare by identity by default. Messages compare by their
    bytes, which is what bit-for-bit replay checks need.

    Generated subclasses (larry.messages) set the class attributes below.
    """

    IDL_NAME: ClassVar[str]
    """The IDL scoped name, e.g. "larry::Distance"."""
    SCHEMA_HASH: ClassVar[str]
    """Hash of the type's full IDL definition; changes when the layout can change (larry.idl.generator)."""
    SIZE: ClassVar[int]
    """Size in bytes, from the C layout rules."""
    ALIGN: ClassVar[int]
    """Alignment in bytes, from the C layout rules."""

    @override
    def __eq__(self, other: object) -> bool:
        """Equal if the same type and the same bytes."""
        return type(other) is type(self) and bytes(self) == bytes(other)  # pyright: ignore[reportArgumentType]

    __hash__ = None  # pyright: ignore[reportAssignmentType]  # mutable: not hashable

    @override
    def __repr__(self) -> str:
        fields = ", ".join(f"{name}={_show(getattr(self, name))}" for name, *_ in self._fields_)
        return f"{type(self).__name__}({fields})"

    __str__ = __repr__

    def copy(self) -> Self:
        """An owned copy (no shared-memory lifetime attached)."""
        return type(self).from_buffer_copy(self)

    @classmethod
    def type_name(cls) -> str:
        """The name iceoryx2 uses to match payload types across processes and
        languages (iceoryx2.type_name.get_type_name calls this). Generated
        messages use their IDL scoped name, e.g. "larry::Distance"."""
        return cls.IDL_NAME


def _show(value: object) -> str:
    """A short repr of one field value: floats to 3 decimals, arrays as lists."""
    if isinstance(value, float):
        return f"{value:.3f}"
    if isinstance(value, ctypes.Array):
        return "[" + ", ".join(_show(v) for v in value) + "]"  # pyright: ignore[reportUnknownVariableType, reportUnknownArgumentType]
    return repr(value)
