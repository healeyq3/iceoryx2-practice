"""Bytes <-> MAVLink messages <-> MavlinkFrame. Pure functions, no I/O.

pymavlink's `MAVLink` object is a stream parser and sender with mutable state
(sequence number, parse buffer, signing). We never keep one: `encode` builds one
per call with an explicit sequence number from the caller's state, and `decode`
uses `MAVLink.decode`, which parses one complete frame without stream state.
One MAVLink frame per frame message. A UDP datagram may hold several frames
(other MAVLink tools pack them); `split_frames` separates them. We send one per datagram.
"""

from dataclasses import dataclass

from larry.core.clock import Time
from larry.mavlink import dialect
from larry.messages import Header, MavlinkFrame

type MavMessage = dialect.MAVLink_message
"""Any decoded MAVLink message of our dialect."""

MAX_FRAME = 280  # MavlinkFrame.data
LINK_DEPTH = 32  # frames a link input (a StreamIn of MavlinkFrame) buffers between two steps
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


def encode(msg: MavMessage, src: Endpoint, seq: int) -> bytes:
    """One MAVLink v2 frame from `src`, with sequence number `seq` mod 256."""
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
    """Wrap frame bytes in a MavlinkFrame message stamped t. Raises ValueError above MAX_FRAME bytes."""
    if len(data) > MAX_FRAME:
        raise ValueError(f"MAVLink frame of {len(data)} bytes exceeds {MAX_FRAME}")
    return MavlinkFrame(Header(t), len(data), tuple(data))


def frame_bytes(frame: MavlinkFrame) -> bytes:
    """The frame bytes of a MavlinkFrame (the first `length` bytes of its fixed-size buffer)."""
    return bytes(frame.data[: frame.length])


STX_V1 = 0xFE
"""MAVLink 1 start byte. Frame: STX, LEN, then 4 header bytes, payload, 2 CRC bytes: LEN + 8 bytes."""
STX_V2 = 0xFD
"""MAVLink 2 start byte. Frame: STX, LEN, INCOMPAT, then 7 header bytes, payload, 2 CRC: LEN + 12 bytes, + 13 if signed."""
SIGNED = 0x01
"""MAVLink 2 incompat flag: the frame carries a 13-byte signature."""


def split_frames(data: bytes) -> list[bytes]:
    """The MAVLink frames in a byte string (a UDP datagram), in order, by their length fields only.

    Bytes before a start byte are skipped (resync); a truncated last frame is
    dropped. Checksums are not checked here: `decode` drops bad frames.
    """
    frames: list[bytes] = []
    i = 0
    while i + 1 < len(data):
        match data[i]:
            case 0xFD if i + 2 < len(data):  # STX_V2
                size = data[i + 1] + 12 + (13 if data[i + 2] & SIGNED else 0)
            case 0xFE:  # STX_V1
                size = data[i + 1] + 8
            case _:
                i += 1
                continue
        if i + size > len(data):
            break
        frames.append(data[i : i + size])
        i += size
    return frames


def pack(msgs: list[MavMessage], src: Endpoint, seq: int, t: Time) -> tuple[int, tuple[MavlinkFrame, ...]]:
    """Encode messages with consecutive sequence numbers; returns (next seq, frames)."""
    frames = tuple(to_frame(encode(m, src, seq + i), t) for i, m in enumerate(msgs))
    return (seq + len(msgs)) % 256, frames


def unpack(frames: tuple[MavlinkFrame, ...]) -> list[MavMessage]:
    """Decode frames, dropping invalid ones (a link may corrupt or truncate)."""
    return [m for m in (decode(frame_bytes(f)) for f in frames) if m is not None]


# --- time ------------------------------------------------------------------------


def to_ms(stamp_ns: Time) -> int:
    """A stamp (ns) as MAVLink `time_boot_ms`: truncated to ms, wrapped to uint32."""
    return (stamp_ns // NS_PER_MS) % MS_WRAP


def from_ms(ms: int, near_ns: Time) -> Time:
    """The stamp (ns) whose time_boot_ms is `ms` and that is closest to `near_ns`.

    Undoes the uint32 wrap, assuming the stamp is within ~24 days of `near_ns`.
    Assumes both sides share a clock (one host computer, or sim time); across computers see enhancements.md E-13.
    """
    near_ms = near_ns // NS_PER_MS
    base = near_ms - near_ms % MS_WRAP + ms
    return min((base - MS_WRAP, base, base + MS_WRAP), key=lambda c: abs(c - near_ms)) * NS_PER_MS
