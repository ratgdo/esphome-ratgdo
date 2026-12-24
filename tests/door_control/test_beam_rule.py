"""beam_rules_out() (beam_rule.h): the presses that may go out with the beam blocked, on Security+ 1.0 and
dry contact. The door commands drop most of the others before they get here; the rule must hold without them."""

from __future__ import annotations

import pytest

from .door import Door, enum_name

STATES = ("UNKNOWN", "OPEN", "CLOSED", "STOPPED", "OPENING", "CLOSING")
ACTIONS = ("CLOSE", "OPEN", "TOGGLE", "STOP")
ANOTHER_COMMAND = (
    "OPEN",
    "CLOSE",
    "POSITION",
    "CLOSE_AFTER_STOP",
    "RETRY_OPEN",
    "RETRY_CLOSE",
)

# Whatever else is known of the door: a closing door may be stopped or turned, a closed one opened
ALWAYS = {
    ("CLOSING", "OPEN"),
    ("CLOSING", "TOGGLE"),
    ("CLOSING", "STOP"),
    ("CLOSED", "OPEN"),
    ("CLOSED", "TOGGLE"),
}
USERS_STOP = ("OPENING", "STOP")

each_press = pytest.mark.parametrize("action", ACTIONS)
in_each_state = pytest.mark.parametrize("state", STATES)


def value(door: Door, enum: str, name: str) -> int:
    """The value of a name, read from the build."""
    return [enum_name(door.lib, enum, i) for i in range(6)].index(name)


def goes_out(  # noqa: PLR0913
    door: Door,
    state: str,
    action: str,
    *,
    came_down: bool = False,
    may_still_close: bool = False,
    own_stop: bool = False,
    following: str = "NONE",
) -> bool:
    pending = door.lib.dc_door_pending(following.encode())
    assert pending >= 0
    return not door.lib.dc_beam_rules_out(
        value(door, "DoorAction", action),
        value(door, "DoorState", state),
        came_down,
        may_still_close,
        own_stop,
        pending,
    )


@each_press
@in_each_state
def test_presses_sent(sp1: Door, state: str, action: str) -> None:
    allowed = ALWAYS | {USERS_STOP}
    assert goes_out(sp1, state, action) == ((state, action) in allowed)


@each_press
@in_each_state
def test_an_open_from_a_stop_only_after_the_door_came_down(
    sp1: Door, state: str, action: str
) -> None:
    allowed = ALWAYS | {USERS_STOP, ("STOPPED", "OPEN")}
    assert goes_out(sp1, state, action, came_down=True) == ((state, action) in allowed)


@each_press
@in_each_state
def test_ratgdos_own_stop_only_while_the_door_closes(
    sp1: Door, state: str, action: str
) -> None:
    assert goes_out(sp1, state, action, own_stop=True) == ((state, action) in ALWAYS)


@each_press
@in_each_state
def test_a_stop_with_a_stop_waiting_is_the_users(
    sp1: Door, state: str, action: str
) -> None:
    allowed = ALWAYS | {USERS_STOP}
    assert goes_out(sp1, state, action, following="STOP") == (
        (state, action) in allowed
    )


@pytest.mark.parametrize("following", ANOTHER_COMMAND)
@each_press
@in_each_state
def test_a_stop_ahead_of_another_command_is_ratgdos_own(
    sp1: Door, state: str, action: str, following: str
) -> None:
    assert goes_out(sp1, state, action, following=following) == (
        (state, action) in ALWAYS
    )


@pytest.mark.parametrize(
    ("action", "sent"),
    [("CLOSE", False), ("OPEN", False), ("TOGGLE", True)],
)
def test_a_toggle_turns_a_door_that_may_still_close(
    dry: Door, action: str, sent: bool
) -> None:
    assert goes_out(dry, "OPENING", action, may_still_close=True) == sent
