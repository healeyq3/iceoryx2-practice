"""Larry's messages: the public import path.

Defined in idl/larry.idl and generated into larry._messages
(`uv run python -m larry.idl`). Do not define payloads by hand here.
"""

import iceoryx2 as iox2

from larry._messages import *  # noqa: F403  (re-export the generated messages)
from larry._messages import HealthEvent
from larry.message import Message as Message

# iceoryx2 forms, for the original tutorial programs (larry.tutorial).
wall_was_hit = iox2.EventId.new(HealthEvent.WALL_WAS_HIT)
battery_is_low = iox2.EventId.new(HealthEvent.BATTERY_IS_LOW)
