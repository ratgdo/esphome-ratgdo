"""The open and close times ratgdo learns from a full move, on every protocol."""

from __future__ import annotations

import pytest

from .door import Door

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
