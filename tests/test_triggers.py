"""Schedule: a node's trigger state (larry.core.triggers). No clock, no transport."""

import pytest

from larry.core.triggers import START, WOKE, Activation, Deadline, Every, Missed, OnWrite, Schedule, Tick, Wrote

MS = 1_000_000


def drain(s: Schedule, until: int) -> list[Activation]:
    """Take every activation up to `until`, as a sim would (now == the next time)."""
    out: list[Activation] = []
    while (t_ns := s.next_ns()) is not None and t_ns <= until:
        act = s.take(t_ns)
        assert act is not None
        out.append(act)
    return out


def test_start_fires_once_at_t0() -> None:
    s = Schedule.of((), t0_ns=5)
    assert s.next_ns() == 5
    assert s.take(5) == Activation(5, frozenset({START}))
    assert s.next_ns() is None


def test_every_fires_on_its_grid_and_merges_with_start() -> None:
    s = Schedule.of((Every(100 * MS), Every(250 * MS, "slow", offset_ns=50 * MS)), t0_ns=0)
    acts = drain(s, 400 * MS)
    assert [(a.t_ns, a.causes) for a in acts] == [
        (0, frozenset({START, Tick("period")})),
        (50 * MS, frozenset({Tick("slow")})),
        (100 * MS, frozenset({Tick("period")})),
        (200 * MS, frozenset({Tick("period")})),
        (300 * MS, frozenset({Tick("period"), Tick("slow")})),
        (400 * MS, frozenset({Tick("period")})),
    ]


def test_on_write_fires_at_the_write_time() -> None:
    s = Schedule.of((OnWrite("x"),), t0_ns=0)
    _ = s.take(0)
    s.written("x", 7)
    s.written("x", 7)  # two writes in one instant: one cause
    s.written("y", 7)  # not a trigger
    assert s.next_ns() == 7
    assert s.take(7) == Activation(7, frozenset({Wrote("x")}))
    assert s.next_ns() is None


def test_deadline_fires_once_then_rearms_on_the_next_write() -> None:
    s = Schedule.of((Deadline("x", 100),), t0_ns=0)
    _ = s.take(0)
    s.written("x", 50)  # re-arms to 150; not an OnWrite trigger, so no activation at 50
    assert s.next_ns() == 150
    assert s.take(150) == Activation(150, frozenset({Missed("x")}))
    assert s.next_ns() is None  # fired; silent until the next write
    s.written("x", 400)
    assert s.next_ns() == 500


def test_wake_at_replaces_and_fires() -> None:
    s = Schedule.of((), t0_ns=0)
    _ = s.take(0)
    s.wake_at(30)
    s.wake_at(20)  # the latest request replaces the earlier one
    assert s.take(20) == Activation(20, frozenset({WOKE}))
    assert s.next_ns() is None


def test_real_time_lateness_skips_whole_periods_and_counts_them() -> None:
    s = Schedule.of((Every(100),), t0_ns=0)
    _ = s.take(0)
    act = s.take(350)  # woke late: ticks 100, 200, 300 are all past
    assert act == Activation(300, frozenset({Tick("period")}))  # t_ns is the scheduled time, not "now"
    assert s.missed_ticks == 2
    assert s.next_ns() == 400


def test_activation_time_is_its_latest_cause() -> None:
    s = Schedule.of((Every(100), OnWrite("x")), t0_ns=0)
    _ = s.take(0)
    s.written("x", 130)
    act = s.take(130)  # real time: tick 100 is late, the write came at 130
    assert act == Activation(130, frozenset({Tick("period"), Wrote("x")}))


def test_bad_declarations_fail() -> None:
    with pytest.raises(ValueError, match="period_ns must be positive"):
        _ = Every(0)
    with pytest.raises(ValueError, match="timeout_ns must be positive"):
        _ = Deadline("x", 0)
    with pytest.raises(ValueError, match="share the name"):
        _ = Schedule.of((Every(1), Every(2)), t0_ns=0)
