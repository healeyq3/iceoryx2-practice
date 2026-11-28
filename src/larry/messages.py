"""Payload types: fixed-size, C-layout (ctypes) so they can live in shared memory.

iceoryx2 matches a payload type across processes by type name, size, and
alignment. The type name is the class name unless the class defines a
`type_name()` classmethod (the IDL generator will use that hook in step 3).
"""

import ctypes
from enum import IntEnum

import iceoryx2 as iox2


class Message(ctypes.Structure):
    """Base for payloads: value equality and a readable repr.

    ctypes structures compare by identity by default. Messages compare by
    their bytes, which is what bit-for-bit replay checks need.
    """

    def __eq__(self, other: object) -> bool:
        return type(other) is type(self) and bytes(self) == bytes(other)  # pyright: ignore[reportArgumentType]

    __hash__ = None  # pyright: ignore[reportAssignmentType]  # mutable: not hashable

    def __repr__(self) -> str:
        fields = ", ".join(f"{name}={_show(getattr(self, name))}" for name, *_ in self._fields_)
        return f"{type(self).__name__}({fields})"

    __str__ = __repr__

    def copy(self) -> "Message":
        """An owned copy (no shared-memory lifetime attached)."""
        return type(self).from_buffer_copy(self)


def _show(value: object) -> str:
    if isinstance(value, float):
        return f"{value:.3f}"
    if isinstance(value, ctypes.Array):
        return "[" + ", ".join(_show(v) for v in value) + "]"  # pyright: ignore[reportUnknownVariableType, reportUnknownArgumentType]
    return repr(value)


class Distance(Message):
    _fields_ = [
        ("distance_in_meters", ctypes.c_double),
        ("some_other_property", ctypes.c_float),
    ]


class Position(Message):
    _fields_ = [("position", ctypes.c_float * 2)]


class State(Message):
    _fields_ = [
        ("position", ctypes.c_float * 2),
        ("speed", ctypes.c_float * 2),  # NOTE(quill): hmm..mean velocity?
    ]


class BrakeCommand(Message):
    """Emergency brake request from the mission unit to the control unit (R-F-04)."""

    _fields_ = [
        ("engaged", ctypes.c_bool),
        ("distance_in_meters", ctypes.c_double),  # the reading that triggered it
    ]


# --- event types ------------------------------------------------------------
# An event service carries one of these, as a stream carries one payload type.
# The graph checks that a port's enum matches its service's enum.


class DistanceEvent(IntEnum):
    """On the distance sensor's event service (event-driven-communication page)."""

    OBSTACLE_TOO_CLOSE = 5


class HealthEvent(IntEnum):
    """On "system_health_events" (event page)."""

    WALL_WAS_HIT = 0
    BATTERY_IS_LOW = 1


# iceoryx2 forms, for the original tutorial programs (larry.tutorial).
wall_was_hit = iox2.EventId.new(HealthEvent.WALL_WAS_HIT)
battery_is_low = iox2.EventId.new(HealthEvent.BATTERY_IS_LOW)
