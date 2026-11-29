"""MAVLink links over UDP (roadmap step 14): frame splitting, link checks, and a real-time run on localhost."""

import subprocess
import sys
from pathlib import Path
from typing import Any

import pytest
from pymavlink.dialects.v10 import common as v1  # pyright: ignore[reportMissingTypeStubs]

from larry.mavlink import dialect
from larry.mavlink.codec import OPERATOR, decode, encode, split_frames
from larry.mavlink.translate import heartbeat
from larry.system.config import ConfigError, load, merge, resolve

CONFIGS = Path(__file__).resolve().parent.parent / "configs"
UDP = (CONFIGS / "larry.toml", CONFIGS / "udp.toml")


def frame(seq: int) -> bytes:
    return encode(heartbeat(dialect.MAV_TYPE_GCS), OPERATOR, seq)


# --- splitting a datagram into frames ---------------------------------------------------------


def test_a_datagram_of_several_frames_splits_into_them() -> None:
    a, b = frame(1), frame(2)
    assert split_frames(a) == [a]
    assert split_frames(a + b) == [a, b]
    assert [decode(f) is not None for f in split_frames(a + b)] == [True, True]


def test_junk_is_skipped_and_a_truncated_last_frame_is_dropped() -> None:
    a, b = frame(1), frame(2)
    assert split_frames(b"\x00\x01" + a) == [a]
    assert split_frames(a + b[:-1]) == [a]
    assert split_frames(b"") == [] and split_frames(b"\xfd") == []


def test_mavlink_1_and_signed_mavlink_2_frames_have_their_own_lengths() -> None:
    mav1: bytes = v1.MAVLink(None, srcSystem=1, srcComponent=1).heartbeat_encode(6, 8, 0, 0, 4, 3).pack(v1.MAVLink(None))  # pyright: ignore[reportUnknownMemberType]
    assert mav1[0] == 0xFE and split_frames(mav1 + frame(3)) == [mav1, frame(3)]
    signed = bytearray(frame(4))
    signed[2] |= 0x01  # incompat flag "signed": 13 signature bytes follow the checksum
    signed += bytes(13)
    assert split_frames(bytes(signed) + frame(5)) == [bytes(signed), frame(5)]


# --- link checks --------------------------------------------------------------------------------


def config_with(override: dict[str, Any]) -> dict[str, Any]:
    return merge(load(*UDP).data, override)


@pytest.mark.parametrize(
    "override,match",
    [
        ({"links": {"mu_cu": {"rx": "cu_uplink"}}}, "must be external"),
        ({"services": {"cu_downlink": {"external": False}}}, "nothing writes it"),
        ({"links": {"mu_cu": {"tx": "mission"}}}, "stream of larry::MavlinkFrame"),
        ({"links": {"extra": {"tx": "cu_uplink", "rx": "cu_downlink", "bind": "127.0.0.1:1", "peer": "127.0.0.1:2"}}}, "also written by link"),
        ({"nodes": {"cu_down": {"enabled": True}}}, "also written by"),
        ({"links": {"mu_cu": {"bind": "localhost"}}}, "host:port"),
        ({"links": {"mu_cu": {"peer": "127.0.0.1:70000"}}}, "host:port"),
    ],
)
def test_link_mistakes_fail_at_load(override: dict[str, Any], match: str) -> None:
    with pytest.raises(ConfigError, match=match):
        _ = resolve(config_with(override))


# --- the whole system over UDP -----------------------------------------------------------------


def larry(*args: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run([sys.executable, "-m", "larry.cli", *args], capture_output=True, text=True, timeout=120, check=False)


def test_links_are_refused_in_sim() -> None:
    result = larry("sim", str(UDP[0]), "-O", str(UDP[1]), "--until", "1")
    assert result.returncode != 0 and "real time only" in result.stdout + result.stderr


def test_the_mission_starts_its_drive_over_udp_in_real_time() -> None:
    # The operator's commands (1-2 s) and the control unit's LEAVE_BASE report (about 7 s) cross real sockets.
    result = larry("real", str(UDP[0]), "-O", str(UDP[1]), "--duration", "9", "--show", "mission")
    out = result.stdout + result.stderr
    assert result.returncode == 0, out
    assert "phase=3" in out, out  # DRIVE_TO_TASK
    for name in ("mu_cu", "cu_mu", "mu_operator", "operator_mu"):
        line = next(ln for ln in out.splitlines() if ln.startswith(f"link {name}:"))
        assert " 0 sent" not in line and " 0 received" not in line, line
