"""The open and close times ratgdo learns from a full move, on every protocol."""

from __future__ import annotations

import pytest

from .door import Door, known_bug, set_up

# Boards whose door state comes from reports: the opener's, or the limit switches'
REPORTING = ("dry", "sp1", "sp2", "sp1_enc", "sp2_enc")
# Opening and closing: where the move starts, its state, the turn's state, where it ends
OPENS = ("CLOSED", "OPENING", "CLOSING", "OPEN")
CLOSES = ("OPEN", "CLOSING", "OPENING", "CLOSED")


@pytest.fixture
def door(request: pytest.FixtureRequest) -> Door:
    """The board named by the test's parameter."""
    return request.getfixturevalue(request.param)


on_reports = pytest.mark.parametrize("door", REPORTING, indirect=True)
both_ways = pytest.mark.parametrize("way", [OPENS, CLOSES], ids=["opens", "closes"])


@on_reports
@both_ways
def test_a_full_move_is_learned(door: Door, way: tuple[str, ...]) -> None:
    start, moves, _, end = way
    door.received(start).received(moves).wait(12000).received(end)
    assert door.duration(closing=way is CLOSES) == 12.0
    assert door.duration(closing=way is OPENS) == 0


@on_reports
@both_ways
def test_a_move_that_turned_twice_is_not_learned(
    door: Door, way: tuple[str, ...]
) -> None:
    """It ends where it was headed, but the time since its start holds the way back too."""
    start, moves, turned, end = way
    door.received(start).received(moves).wait(5000).received(turned).wait(5000)
    door.received(moves).wait(5000).received(end)
    assert door.duration(closing=way is CLOSES) == 0


@on_reports
@both_ways
def test_a_move_that_stopped_on_the_way_is_not_learned(
    door: Door, way: tuple[str, ...]
) -> None:
    start, moves, _, end = way
    door.received(start).received(moves).wait(5000).received("STOPPED").wait(5000)
    door.received(moves).wait(5000).received(end)
    assert door.duration(closing=way is CLOSES) == 0


@on_reports
@both_ways
def test_a_move_that_turned_back_is_not_learned(
    door: Door, way: tuple[str, ...]
) -> None:
    start, moves, turned, _ = way
    door.received(start).received(moves).wait(5000).received(turned).wait(5000)
    door.received(start)
    assert door.duration() == 0
    assert door.duration(closing=True) == 0


@on_reports
@both_ways
def test_the_next_full_move_is_learned(door: Door, way: tuple[str, ...]) -> None:
    start, moves, turned, end = way
    door.received(start).received(moves).wait(5000).received(turned).wait(5000)
    door.received(moves).wait(5000).received(end).wait(5000)
    door.received(turned).wait(14000).received(start).wait(5000)
    door.received(moves).wait(12000).received(end)
    assert door.duration(closing=way is CLOSES) == 12.0
    assert door.duration(closing=way is OPENS) == 14.0


@pytest.mark.parametrize(("at", "way"), [(0, +1), (60, -1)], ids=["opens", "closes"])
def test_the_encoder_shows_a_move_that_turned_twice(
    dc: Door, at: int, way: int
) -> None:
    dc.calibrated(opened=60, at=at)
    dc.steps(30, way, 150).wait(150).steps(15, -way, 150).wait(150)
    dc.steps(35, way, 150).soft_stop_steps(10, way).wait(12000)
    assert dc.state == ("OPEN" if way > 0 else "CLOSED")
    assert dc.duration(closing=way < 0) == 0


@pytest.mark.parametrize(("at", "way"), [(0, +1), (60, -1)], ids=["opens", "closes"])
def test_the_encoder_shows_a_full_move(dc: Door, at: int, way: int) -> None:
    dc.calibrated(opened=60, at=at)
    m = dc.now
    dc.steps(50, way, 150).wait(150).soft_stop_steps(10, way)
    travel = (dc.now - m) / 1000
    dc.wait(12000)
    assert dc.duration(closing=way < 0) == pytest.approx(travel, abs=0.06)


@pytest.mark.parametrize(
    "now",
    [
        pytest.param(2**31 + 77, id="25-days"),
        pytest.param(
            2**32 - 5000,
            id="rollover",
            marks=known_bug("learns -4294955 s when millis() starts again at 0"),
        ),
    ],
)
@on_reports
@both_ways
def test_a_full_move_after_weeks_without_a_restart_is_learned(
    door: Door, way: tuple[str, ...], now: int
) -> None:
    """To a tenth of a second also once millis() is large, and as it starts again at 0 during the move."""
    start, moves, _, end = way
    door.received(start).set_now(now).received(moves).wait(12300).received(end)
    assert door.duration(closing=way is CLOSES) == pytest.approx(12.3)


@known_bug("the time since the start is learned, stop or not")
def test_a_move_a_stop_went_out_for_is_not_learned(dry: Door) -> None:
    """The opener may have stopped the door, and someone else started it again before it settled."""
    dry.close_limit(True).open().close_limit(False).wait(5000)
    dry.stop().wait(1500).open_limit(True)
    set_up(dry, dry.state == "OPEN")
    assert dry.duration() == 0


@known_bug("the read during a move also counts for the next one")
def test_the_move_after_a_status_read_during_a_move_is_learned(sp2: Door) -> None:
    """The opener ignores the STOP, so ratgdo reads the status while the door closes: that move may
    have begun earlier, the next one has not."""
    sp2.received("OPEN").received("CLOSING").wait(3000).stop().wait(6000)
    set_up(sp2, any("GET_STATUS" in packet for packet in sp2.transmits()))
    sp2.received("CLOSED").wait(3000)
    set_up(sp2, sp2.duration(closing=True) == 0)
    sp2.received("OPENING").wait(12000).received("OPEN")
    assert sp2.duration() == 12.0
