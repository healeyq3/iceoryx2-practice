import ctypes
import iceoryx2 as iox2

class Distance(ctypes.Structure):
    _fields_ = [
            ("distance_in_meters", ctypes.c_double),
            ("some_other_property", ctypes.c_float),
        ]

    def __str__(self) -> str:
        return (
            f"Distance {{ distance_in_meters: {self.distance_in_meters}, "
            f"some_other_property: {self.some_other_property} }}"
        )

class Position(ctypes.Structure):
    _fields_ = [
        ("position", ctypes.c_float * 2)
    ]


class State(ctypes.Structure):
    _fields_ = [
        ("position", ctypes.c_float * 2),
        ("speed", ctypes.c_float * 2) # NOTE(quill): hmm..mean velocity?
    ]

wall_was_hit = iox2.EventId.new(0)

battery_is_low = iox2.EventId.new(1)
