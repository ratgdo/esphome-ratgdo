"""How the hub's values reach their subscribers (observable.h)."""

from __future__ import annotations

from .door import Door


def test_the_door_state_subscriber_hears_every_position_change(sp2: Door) -> None:
    """The cover subscribes to the door state and reads the position too."""
    sp2.set_position(0.25).set_position(0.5).set_position(0.75)
    assert sp2.door_state_calls == 3


def test_an_unchanged_position_is_not_announced(sp2: Door) -> None:
    sp2.set_position(0.25).set_position(0.25)
    assert sp2.door_state_calls == 1


def test_a_restored_position_is_not_announced(sp2: Door) -> None:
    """It comes from the cover, which knows it."""
    sp2.restored_position(0.25)
    assert sp2.door_state_calls == 0


def test_a_second_subscriber_is_reported_and_replaces_the_first(sp2: Door) -> None:
    """Codegen joins the entities of a value into one function, so a second one is a mistake."""
    sp2.subscribe_twice(3)
    assert [(e.kind, e.text) for e in sp2.since()] == [
        ("log", "E multiple subscribers"),
        ("second", "3"),
    ]
