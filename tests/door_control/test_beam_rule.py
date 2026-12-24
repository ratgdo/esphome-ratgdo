"""beam_rules_out() (beam_rule.h): the presses that may go out with the beam blocked, on Security+ 1.0 and
dry contact. The door commands drop most of the others before they get here; the rule must hold without them."""

from __future__ import annotations

import pytest

from .door import Door
from .test_enum_names import ENUM_NAMES

STATES = ENUM_NAMES["DoorState"]
ACTIONS = ["CLOSE", "OPEN", "TOGGLE", "STOP"]
# DoorPending (door_control.h), in value order
PENDING = [
    "NONE",
    "STOP",
    "OPEN",
    "CLOSE",
    "POSITION",
    "CLOSE_AFTER_STOP",
    "RETRY_OPEN",
    "RETRY_CLOSE",
]

# Whatever else is known of the door: a closing door may be stopped or turned, a closed one opened
ALWAYS = {
    ("CLOSING", "OPEN"),
    ("CLOSING", "TOGGLE"),
    ("CLOSING", "STOP"),
    ("CLOSED", "OPEN"),
    ("CLOSED", "TOGGLE"),
}
USERS_STOP = ("OPENING", "STOP")


def sent(
    door: Door,
    *,
    came_down: bool = False,
    own_stop: bool = False,
    following: str = "NONE",
) -> set[tuple[str, str]]:
    """Each state and the presses that may go out in it."""
    return {
        (state, action)
        for state in STATES
        for action in ACTIONS
        if not door.lib.dc_beam_rules_out(
            ACTIONS.index(action),
            STATES.index(state),
            came_down,
            False,
            own_stop,
            PENDING.index(following),
        )
    }


def test_presses_sent(sp1: Door) -> None:
    assert sent(sp1) == ALWAYS | {USERS_STOP}


def test_an_open_from_a_stop_only_after_the_door_came_down(sp1: Door) -> None:
    assert sent(sp1, came_down=True) == ALWAYS | {USERS_STOP, ("STOPPED", "OPEN")}


def test_ratgdos_own_stop_only_while_the_door_closes(sp1: Door) -> None:
    assert sent(sp1, own_stop=True) == ALWAYS


def test_a_stop_with_a_stop_waiting_is_the_users(sp1: Door) -> None:
    assert sent(sp1, following="STOP") == ALWAYS | {USERS_STOP}


@pytest.mark.parametrize("following", PENDING[2:])
def test_a_stop_ahead_of_another_command_is_ratgdos_own(
    sp1: Door, following: str
) -> None:
    assert sent(sp1, following=following) == ALWAYS


@pytest.mark.parametrize(
    ("action", "ruled_out"),
    [("CLOSE", True), ("OPEN", True), ("TOGGLE", False)],
)
def test_a_toggle_turns_a_door_that_may_still_close(
    dry: Door, action: str, ruled_out: bool
) -> None:
    assert (
        bool(
            dry.lib.dc_beam_rules_out(
                ACTIONS.index(action), STATES.index("OPENING"), False, True, False, 0
            )
        )
        is ruled_out
    )
