"""Security+ with a closing delay: a Close held back while someone opens the door.

The last press wins: a door opened from a remote or the wall during the delay is left alone. The dry
contact cases are in test_commands.py and test_dry_contact.py.
"""

from __future__ import annotations

from collections.abc import Callable

from .door import BEAM_SENSOR_OR_NONE, Door, known_bug, set_up

held_close_sent = known_bug(
    "a Close held back by the closing delay goes out to a door opened in the meantime"
)


@held_close_sent
@BEAM_SENSOR_OR_NONE
def test_secplus1_held_close_is_dropped_once_the_door_opens(
    sp1_delay: Door, fit: Callable[[Door], Door]
) -> None:
    """The press would stop the door partway or turn it."""
    fit(sp1_delay).opener("STOPPED").closing_delay(5)
    m = sp1_delay.mark()
    sp1_delay.close().wait(3000).opener("OPENING").wait(5000)
    assert sp1_delay.transmits(m) == [], sp1_delay.trace(m)


@held_close_sent
def test_secplus1_held_close_is_dropped_for_a_door_that_opened_within_the_delay(
    sp1_delay: Door,
) -> None:
    """A press would close it on whoever has just opened it."""
    sp1_delay.opener("STOPPED").closing_delay(9)
    m = sp1_delay.mark()
    sp1_delay.close().wait(2000)
    set_up(sp1_delay, sp1_delay.timer_pending("door_action"))
    sp1_delay.opener("OPENING")
    assert not sp1_delay.timer_pending("door_action")  # the warning ends at once
    sp1_delay.wait(5000).opener("OPEN").wait(6000)
    assert sp1_delay.transmits(m) == [], sp1_delay.trace(m)


@held_close_sent
def test_secplus1_held_close_is_dropped_for_a_door_opened_and_stopped_within_the_delay(
    sp1_delay: Door,
) -> None:
    sp1_delay.opener("STOPPED").closing_delay(9)
    m = sp1_delay.mark()
    sp1_delay.close().wait(1000).opener("OPENING").wait(2000).opener("STOPPED").wait(
        9000
    )
    assert sp1_delay.transmits(m) == [], sp1_delay.trace(m)


@held_close_sent
def test_secplus1_held_close_at_closed_is_dropped_once_the_door_opens(
    sp1_delay: Door,
) -> None:
    """Such as a nightly Close of a door that is closed already."""
    sp1_delay.obstruction_sensor().opener("CLOSED").closing_delay(5)
    m = sp1_delay.mark()
    sp1_delay.close().wait(3000).opener("OPENING").wait(5000)
    assert sp1_delay.transmits(m) == [], sp1_delay.trace(m)


@held_close_sent
def test_secplus1_held_move_down_is_dropped_once_the_door_opens(
    sp1_delay: Door,
) -> None:
    """With the STOP it planned: the door goes on to the open end."""
    sp1_delay.opener("OPEN").durations(10, 10).opener("STOPPED").closing_delay(5)
    m = sp1_delay.mark()
    sp1_delay.position(0.2).wait(3000).opener("OPENING").wait(12000)
    assert sp1_delay.transmits(m) == [], sp1_delay.trace(m)


@held_close_sent
def test_secplus1_held_close_after_a_stop_is_dropped_once_the_door_opens(
    sp1_delay: Door,
) -> None:
    """A Close while the door opens stops it, and somebody opens it again during the delay."""
    sp1_delay.opener("OPENING").closing_delay(5)
    m = sp1_delay.mark()
    sp1_delay.close().wait(500).opener("STOPPED").wait(2500)
    set_up(sp1_delay, sp1_delay.timer_pending("door_action"))
    sp1_delay.opener("OPENING").wait(5000)
    assert sp1_delay.transmits(m) == ["TOGGLE_DOOR_PRESS"], sp1_delay.trace(m)


def test_secplus1_held_close_goes_out_after_the_late_report_of_an_open_before_it(
    sp1_delay: Door,
) -> None:
    """That OPENING answers ratgdo's own Open, which the Close came after."""
    sp1_delay.opener("CLOSED").closing_delay(5)
    m = sp1_delay.mark()
    sp1_delay.open().wait(300).close().wait(400).opener("OPENING").wait(700).opener(
        "STOPPED"
    ).wait(8000)
    assert sp1_delay.transmits(m) == ["TOGGLE_DOOR_PRESS", "TOGGLE_DOOR_PRESS"], (
        sp1_delay.trace(m)
    )


def test_secplus1_held_toggle_goes_out_while_the_door_opens(sp1_delay: Door) -> None:
    """It stops the door, as a Toggle does."""
    sp1_delay.opener("STOPPED").closing_delay(5)
    m = sp1_delay.mark()
    sp1_delay.toggle().wait(3000).opener("OPENING").wait(5000)
    assert sp1_delay.transmits(m) == ["TOGGLE_DOOR_PRESS"], sp1_delay.trace(m)


@held_close_sent
@BEAM_SENSOR_OR_NONE
def test_secplus2_held_close_is_dropped_once_the_door_opens(
    sp2_delay: Door, fit: Callable[[Door], Door]
) -> None:
    """The press would stop the door partway or turn it."""
    fit(sp2_delay).received("STOPPED").closing_delay(5)
    m = sp2_delay.mark()
    sp2_delay.close().wait(3000).received("OPENING").wait(5000)
    assert sp2_delay.actions(m) == [], sp2_delay.trace(m)


@held_close_sent
def test_secplus2_held_close_is_dropped_for_a_door_that_opened_within_the_delay(
    sp2_delay: Door,
) -> None:
    """A press would close it on whoever has just opened it."""
    sp2_delay.received("STOPPED").closing_delay(9)
    m = sp2_delay.mark()
    sp2_delay.close().wait(2000)
    set_up(sp2_delay, sp2_delay.timer_pending("door_action"))
    sp2_delay.received("OPENING")
    assert not sp2_delay.timer_pending("door_action")  # the warning ends at once
    sp2_delay.wait(5000).received("OPEN").wait(6000)
    assert sp2_delay.actions(m) == [], sp2_delay.trace(m)


@held_close_sent
def test_secplus2_held_close_is_dropped_for_a_door_opened_and_stopped_within_the_delay(
    sp2_delay: Door,
) -> None:
    sp2_delay.received("STOPPED").closing_delay(9)
    m = sp2_delay.mark()
    sp2_delay.close().wait(1000).received("OPENING").wait(2000).received(
        "STOPPED"
    ).wait(9000)
    assert sp2_delay.actions(m) == [], sp2_delay.trace(m)


@held_close_sent
def test_secplus2_held_close_at_closed_is_dropped_once_the_door_opens(
    sp2_delay: Door,
) -> None:
    """Such as a nightly Close of a door that is closed already."""
    sp2_delay.obstruction_sensor().received("CLOSED").closing_delay(5)
    m = sp2_delay.mark()
    sp2_delay.close().wait(3000).received("OPENING").wait(5000)
    assert sp2_delay.actions(m) == [], sp2_delay.trace(m)


@held_close_sent
def test_secplus2_held_move_down_is_dropped_once_the_door_opens(
    sp2_delay: Door,
) -> None:
    """With the STOP it planned: the door goes on to the open end."""
    sp2_delay.received("OPEN").durations(10, 10).received("STOPPED").closing_delay(5)
    m = sp2_delay.mark()
    sp2_delay.position(0.2).wait(3000).received("OPENING").wait(12000)
    assert sp2_delay.actions(m) == [], sp2_delay.trace(m)


@held_close_sent
def test_secplus2_held_close_after_a_stop_is_dropped_once_the_door_opens(
    sp2_delay: Door,
) -> None:
    """A Close while the door opens stops it, and somebody opens it again during the delay."""
    sp2_delay.received("OPENING").closing_delay(5)
    m = sp2_delay.mark()
    sp2_delay.close().wait(500).received("STOPPED").wait(2500)
    set_up(sp2_delay, sp2_delay.timer_pending("door_action"))
    sp2_delay.received("OPENING").wait(5000)
    assert sp2_delay.actions(m) == ["STOP"], sp2_delay.trace(m)


def test_secplus2_held_close_goes_out_after_the_late_report_of_an_open_before_it(
    sp2_delay: Door,
) -> None:
    """That OPENING answers ratgdo's own Open, which the Close came after."""
    sp2_delay.received("CLOSED").closing_delay(5)
    m = sp2_delay.mark()
    sp2_delay.open().wait(300).close().wait(400).received("OPENING").wait(700).received(
        "STOPPED"
    ).wait(8000)
    assert sp2_delay.actions(m) == ["OPEN", "STOP", "TOGGLE"], sp2_delay.trace(m)


def test_secplus2_held_toggle_goes_out_while_the_door_opens(sp2_delay: Door) -> None:
    """It stops the door, as a Toggle does."""
    sp2_delay.received("STOPPED").closing_delay(5)
    m = sp2_delay.mark()
    sp2_delay.toggle().wait(3000).received("OPENING").wait(5000)
    assert sp2_delay.actions(m) == ["TOGGLE"], sp2_delay.trace(m)
