"""Security+ with a closing delay: a Close held back while someone opens the door.

The last press wins: a door opened from a remote or the wall during the delay is left alone. The dry
contact cases are in test_commands.py and test_dry_contact.py.
"""

from __future__ import annotations

from collections.abc import Callable

from .door import BEAM_SENSOR_OR_NONE, Door, set_up


@BEAM_SENSOR_OR_NONE
def test_secplus1_held_back_close_is_dropped_once_the_door_opens(
    sp1_delay: Door, fit: Callable[[Door], Door]
) -> None:
    """The press would stop the door partway or turn it."""
    fit(sp1_delay).opener("STOPPED").closing_delay(5)
    m = sp1_delay.mark()
    sp1_delay.close().run(3000)
    set_up(sp1_delay, sp1_delay.timer_pending("door_action"))
    sp1_delay.opener("OPENING")
    assert not sp1_delay.timer_pending("door_action")  # the warning ends at once
    sp1_delay.run(5000)
    assert sp1_delay.presses(m) == 0, sp1_delay.trace(m)


def test_secplus1_held_back_close_is_dropped_for_a_door_that_reads_open(
    sp1_delay: Door,
) -> None:
    """The OPENING was lost. A press would close the door on whoever has just opened it."""
    sp1_delay.opener("STOPPED").closing_delay(9)
    m = sp1_delay.mark()
    sp1_delay.close().run(5000)
    set_up(sp1_delay, sp1_delay.timer_pending("door_action"))
    sp1_delay.opener("OPEN").run(6000)
    assert sp1_delay.presses(m) == 0, sp1_delay.trace(m)


def test_secplus1_held_back_close_at_closed_is_dropped_once_the_door_opens(
    sp1_delay: Door,
) -> None:
    """Such as a nightly Close of a door that is closed already."""
    sp1_delay.obstruction_sensor().opener("CLOSED").closing_delay(5)
    m = sp1_delay.mark()
    sp1_delay.close().run(3000)
    set_up(sp1_delay, sp1_delay.timer_pending("door_action"))
    sp1_delay.opener("OPENING").run(5000)
    assert sp1_delay.presses(m) == 0, sp1_delay.trace(m)


def test_secplus1_held_back_move_down_is_dropped_once_the_door_opens(
    sp1_delay: Door,
) -> None:
    """With the STOP it planned: the door goes on to the open end."""
    sp1_delay.opener("OPEN").durations(10, 10).opener("STOPPED").closing_delay(5)
    m = sp1_delay.mark()
    sp1_delay.position(0.2).run(3000)
    set_up(sp1_delay, sp1_delay.timer_pending("door_action"))
    sp1_delay.opener("OPENING").run(12000)
    assert sp1_delay.presses(m) == 0, sp1_delay.trace(m)


def test_secplus1_held_back_close_after_a_stop_is_dropped_once_the_door_opens(
    sp1_delay: Door,
) -> None:
    """A Close while the door opens stops it, and somebody opens it again at once: no answer to the STOP."""
    sp1_delay.opener("OPENING").closing_delay(5)
    m = sp1_delay.mark()
    sp1_delay.close().run(500).opener("STOPPED").run(300)
    set_up(sp1_delay, sp1_delay.timer_pending("door_action"))
    sp1_delay.opener("OPENING").run(5000)
    assert sp1_delay.presses(m) == 1, sp1_delay.trace(m)


def test_secplus1_held_back_close_goes_out_to_a_door_first_reported_open(
    sp1_delay: Door,
) -> None:
    """Nobody opened it: the opener's first report comes during the delay."""
    sp1_delay.obstruction_sensor().closing_delay(5).run(6000)
    m = sp1_delay.mark()
    sp1_delay.close().run(3000)
    set_up(
        sp1_delay,
        sp1_delay.state == "UNKNOWN" and sp1_delay.timer_pending("door_action"),
    )
    sp1_delay.opener("OPEN").run(3000)
    assert sp1_delay.presses(m) == 1, sp1_delay.trace(m)


def test_secplus1_held_back_close_goes_out_after_an_open_before_it_ends(
    sp1_delay: Door,
) -> None:
    """The Open's press should close the door, so the Close takes no press. The door opens instead, and
    reaches the end during the delay: ratgdo's own move, not somebody's."""
    sp1_delay.closing_delay(20).opener("STOPPED").run(5000)
    m = sp1_delay.mark()
    sp1_delay.open().run(100).close().run(300).opener("OPENING").run(12000)
    sp1_delay.opener("OPEN").run(7000)
    set_up(sp1_delay, sp1_delay.presses(m) == 1)
    sp1_delay.run(2000)
    assert sp1_delay.presses(m) == 2, sp1_delay.trace(m)


def test_secplus1_held_back_toggle_goes_out_while_the_door_opens(
    sp1_delay: Door,
) -> None:
    """It stops the door, as a Toggle does."""
    sp1_delay.opener("STOPPED").closing_delay(5)
    m = sp1_delay.mark()
    sp1_delay.toggle().run(3000)
    set_up(sp1_delay, sp1_delay.timer_pending("door_action"))
    sp1_delay.opener("OPENING").run(5000)
    assert sp1_delay.presses(m) == 1, sp1_delay.trace(m)


@BEAM_SENSOR_OR_NONE
def test_secplus2_held_back_close_is_dropped_once_the_door_opens(
    sp2_delay: Door, fit: Callable[[Door], Door]
) -> None:
    """The press would stop the door partway or turn it."""
    fit(sp2_delay).received("STOPPED").closing_delay(5)
    m = sp2_delay.mark()
    sp2_delay.close().wait(3000)
    set_up(sp2_delay, sp2_delay.timer_pending("door_action"))
    sp2_delay.received("OPENING")
    assert not sp2_delay.timer_pending("door_action")  # the warning ends at once
    sp2_delay.wait(5000)
    assert sp2_delay.actions(m) == [], sp2_delay.trace(m)


def test_secplus2_held_back_close_is_dropped_for_a_door_that_reads_open(
    sp2_delay: Door,
) -> None:
    """The OPENING was lost. A press would close the door on whoever has just opened it."""
    sp2_delay.received("STOPPED").closing_delay(9)
    m = sp2_delay.mark()
    sp2_delay.close().wait(5000)
    set_up(sp2_delay, sp2_delay.timer_pending("door_action"))
    sp2_delay.received("OPEN").wait(6000)
    assert sp2_delay.actions(m) == [], sp2_delay.trace(m)


def test_secplus2_held_back_close_at_closed_is_dropped_once_the_door_opens(
    sp2_delay: Door,
) -> None:
    """Such as a nightly Close of a door that is closed already."""
    sp2_delay.obstruction_sensor().received("CLOSED").closing_delay(5)
    m = sp2_delay.mark()
    sp2_delay.close().wait(3000)
    set_up(sp2_delay, sp2_delay.timer_pending("door_action"))
    sp2_delay.received("OPENING").wait(5000)
    assert sp2_delay.actions(m) == [], sp2_delay.trace(m)


def test_secplus2_held_back_move_down_is_dropped_once_the_door_opens(
    sp2_delay: Door,
) -> None:
    """With the STOP it planned: the door goes on to the open end."""
    sp2_delay.received("OPEN").durations(10, 10).received("STOPPED").closing_delay(5)
    m = sp2_delay.mark()
    sp2_delay.position(0.2).wait(3000)
    set_up(sp2_delay, sp2_delay.timer_pending("door_action"))
    sp2_delay.received("OPENING").wait(12000)
    assert sp2_delay.actions(m) == [], sp2_delay.trace(m)


def test_secplus2_held_back_close_after_a_stop_is_dropped_once_the_door_opens(
    sp2_delay: Door,
) -> None:
    """A Close while the door opens stops it, and somebody opens it again at once: no answer to the STOP."""
    sp2_delay.received("OPENING").closing_delay(5)
    m = sp2_delay.mark()
    sp2_delay.close().wait(500).received("STOPPED").wait(300)
    set_up(sp2_delay, sp2_delay.timer_pending("door_action"))
    sp2_delay.received("OPENING").wait(5000)
    assert sp2_delay.actions(m) == ["STOP"], sp2_delay.trace(m)


def test_secplus2_held_back_close_goes_out_to_a_door_first_reported_open(
    sp2_delay: Door,
) -> None:
    """Nobody opened it: the opener's first report comes during the delay."""
    sp2_delay.obstruction_sensor().closing_delay(5).wait(6000)
    m = sp2_delay.mark()
    sp2_delay.close().wait(3000)
    set_up(
        sp2_delay,
        sp2_delay.state == "UNKNOWN" and sp2_delay.timer_pending("door_action"),
    )
    sp2_delay.received("OPEN").wait(3000)
    assert sp2_delay.actions(m) == ["CLOSE"], sp2_delay.trace(m)


def test_secplus2_held_back_toggle_goes_out_while_the_door_opens(
    sp2_delay: Door,
) -> None:
    """It stops the door, as a Toggle does."""
    sp2_delay.received("STOPPED").closing_delay(5)
    m = sp2_delay.mark()
    sp2_delay.toggle().wait(3000)
    set_up(sp2_delay, sp2_delay.timer_pending("door_action"))
    sp2_delay.received("OPENING").wait(5000)
    assert sp2_delay.actions(m) == ["TOGGLE"], sp2_delay.trace(m)


def test_secplus1_held_back_close_is_dropped_once_the_door_opens_with_an_encoder(
    sp1_enc_delay: Door,
) -> None:
    """The opener's report also teaches the encoder its direction."""
    sp1_enc_delay.calibrated(at=50).closing_delay(5).opener("STOPPED").run(3000)
    m = sp1_enc_delay.mark()
    sp1_enc_delay.close().run(3000)
    set_up(sp1_enc_delay, sp1_enc_delay.timer_pending("door_action"))
    sp1_enc_delay.steps(6, +1, 150).opener("OPENING").steps(12, +1, 150).run(5000)
    assert sp1_enc_delay.presses(m) == 0, sp1_enc_delay.trace(m)


def test_secplus1_held_back_close_goes_out_after_a_wobble_of_the_encoder(
    sp1_enc_delay: Door,
) -> None:
    sp1_enc_delay.calibrated(at=50).closing_delay(5).opener("STOPPED").run(3000)
    m = sp1_enc_delay.mark()
    sp1_enc_delay.close().run(2000).steps(1, +1, 150).run(4000)
    assert sp1_enc_delay.presses(m) == 1, sp1_enc_delay.trace(m)


def test_secplus2_held_back_close_is_dropped_once_the_encoder_shows_the_door_opens(
    sp2_enc_delay: Door,
) -> None:
    """The count shows it before the opener reports it."""
    sp2_enc_delay.calibrated(at=50).closing_delay(5).received("STOPPED").wait(3000)
    m = sp2_enc_delay.mark()
    sp2_enc_delay.close().wait(3000)
    set_up(sp2_enc_delay, sp2_enc_delay.timer_pending("door_action"))
    sp2_enc_delay.steps(12, +1, 150)
    set_up(sp2_enc_delay, sp2_enc_delay.states(m) == ["OPENING"])
    sp2_enc_delay.wait(300).received("OPENING").wait(5000)
    assert sp2_enc_delay.actions(m) == [], sp2_enc_delay.trace(m)


def test_secplus2_held_back_close_goes_out_after_a_wobble_of_the_encoder(
    sp2_enc_delay: Door,
) -> None:
    sp2_enc_delay.calibrated(at=50).closing_delay(5).received("STOPPED").wait(3000)
    m = sp2_enc_delay.mark()
    sp2_enc_delay.close().wait(2000).steps(1, +1, 150).wait(4000)
    assert sp2_enc_delay.actions(m) == ["TOGGLE"], sp2_enc_delay.trace(m)
