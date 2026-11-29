"""Bytes <-> MAVLink messages <-> MavlinkFrame. Pure functions, no I/O.

pymavlink's `MAVLink` object is a stream parser and sender with mutable state
(sequence number, parse buffer, signing). We never keep one: `encode` builds one
per call with an explicit sequence number from the caller's state, and `decode`
uses `MAVLink.decode`, which parses one complete frame without stream state.
One MAVLink frame per frame message (and per UDP datagram).
"""

from dataclasses import dataclass

from larry.clock import Time
from larry.mavlink import dialect
from larry.messages import Header, MavlinkFrame

type MavMessage = dialect.MAVLink_message

MAX_FRAME = 280  # MavlinkFrame.data
NS_PER_MS = 1_000_000
MS_WRAP = 2**32  # time_boot_ms is uint32: it wraps after 49.7 days


@dataclass(frozen=True, slots=True)
class Endpoint:
    """A MAVLink system/component id pair."""

    system: int
    component: int


# Toy ids. 255 and 190 are the usual ground-station ids.
MISSION_UNIT = Endpoint(1, dialect.MAV_COMP_ID_ONBOARD_COMPUTER)
CONTROL_UNIT = Endpoint(2, dialect.MAV_COMP_ID_AUTOPILOT1)
OPERATOR = Endpoint(255, dialect.MAV_COMP_ID_MISSIONPLANNER)
LOCKSTEP = Endpoint(250, dialect.MAV_COMP_ID_SYSTEM_CONTROL)  # LARRY_TICK markers of lockstep links (sim only)


def encode(msg: MavMessage, src: Endpoint, seq: int) -> bytes:
    mav = dialect.MAVLink(None, src.system, src.component)
    mav.seq = seq % 256
    return msg.pack(mav)


def decode(data: bytes) -> MavMessage | None:
    """One complete frame -> message; None if it is not a valid frame of this dialect."""
    try:
        return dialect.MAVLink(None).decode(bytearray(data))
    except (dialect.MAVError, IndexError, ValueError):
        return None


def to_frame(data: bytes, t: Time) -> MavlinkFrame:
    if len(data) > MAX_FRAME:
        raise ValueError(f"MAVLink frame of {len(data)} bytes exceeds {MAX_FRAME}")
    frame = MavlinkFrame(header=Header(stamp_ns=t), length=len(data))
    frame.data[: len(data)] = data
    return frame


def frame_bytes(frame: MavlinkFrame) -> bytes:
    return bytes(frame.data[: frame.length])


def pack(msgs: list[MavMessage], src: Endpoint, seq: int, t: Time) -> tuple[int, tuple[MavlinkFrame, ...]]:
    """Encode messages with consecutive sequence numbers; returns (next seq, frames)."""
    frames = tuple(to_frame(encode(m, src, seq + i), t) for i, m in enumerate(msgs))
    return (seq + len(msgs)) % 256, frames


def unpack(frames: tuple[MavlinkFrame, ...]) -> list[MavMessage]:
    """Decode frames, dropping invalid ones (a link may corrupt or truncate)."""
    return [m for m in (decode(frame_bytes(f)) for f in frames) if m is not None]


# --- time ------------------------------------------------------------------------


def to_ms(stamp_ns: Time) -> int:
    return (stamp_ns // NS_PER_MS) % MS_WRAP


def from_ms(ms: int, near_ns: Time) -> Time:
    """The stamp (ns) whose time_boot_ms is `ms` and that is closest to `near_ns`.

    Undoes the uint32 wrap, assuming the stamp is within ~24 days of `near_ns`.
    Assumes both sides share a clock (one host, or lockstep sim time): E-13.
    """
    near_ms = near_ns // NS_PER_MS
    base = near_ms - near_ms % MS_WRAP + ms
    return min((base - MS_WRAP, base, base + MS_WRAP), key=lambda c: abs(c - near_ms)) * NS_PER_MS
