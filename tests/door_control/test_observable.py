"""How the hub's values reach their subscribers (observable.h)."""

from __future__ import annotations

from .door import Door


def test_door_state_subscribers_hear_every_position_change(sp2: Door) -> None:
    """The cover and the vehicle sensors subscribe to the door state and read the position too."""
    assert sp2.position_subscribers(0.25, 0.5, 0.75) == [(3, 0.75), (3, 0.75)]


def test_an_unchanged_position_is_not_announced(sp2: Door) -> None:
    assert sp2.position_subscribers(0.25, 0.25, 0.5, 0.5) == [(2, 0.5), (2, 0.5)]
