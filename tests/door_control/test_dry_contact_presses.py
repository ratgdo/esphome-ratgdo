"""Dry contact without an encoder, against a modelled single-button opener: every command is a
pulse on the one button output (tx), and the opener only counts a press when the line rises after
being released. Tests marked known_bug are cases main gets wrong, written as the behaviour wanted.
"""

from __future__ import annotations

from .door import Door, known_bug

# How long the line must be low before the opener counts the next rise as a new press; on the
# bench a Stop 50 ms after the previous press released counted
OPENER_RELEASE_MS = 50
# From a stop near 70 % to the open limit: 3 s at full speed, then the soft-stop slowdown into the
# limit (the bench door arrives about 5 s after the press)
OPEN_ARRIVAL_MS = 5000


def opener_presses(d: Door, mark: int) -> list[int]:
    """When the opener saw a press: tx rising after being low for OPENER_RELEASE_MS."""
    presses: list[int] = []
    high = False
    released_at = -OPENER_RELEASE_MS
    for e in d.pins(mark):
        pin, level = e.text.split(" ")
        if pin != "tx":
            continue
        if level == "1" and not high and e.t - released_at >= OPENER_RELEASE_MS:
            presses.append(e.t)
        if level == "0" and high:
            released_at = e.t
        high = level == "1"
    return presses


def single_button_opener_stopped_mid_close(d: Door, presses: list[int]) -> str:
    """Where a single-button opener, stopped mid-close, ends after the presses: a press at rest
    reverses its last move, a press while moving stops it. A door still opening OPEN_ARRIVAL_MS
    after it started reaches the open limit, which the model then drives.
    """
    started: int | None = None
    up = False  # its last move was down
    for t in presses:
        if started is None:
            started, up = t, not up
        else:
            started = None
    if started is None:
        return "STOPPED"
    if up and d.now - started >= OPEN_ARRIVAL_MS:
        d.open_limit(True)
        return "OPEN"
    return "OPENING" if up else "CLOSING"


@known_bug(
    "a Stop while the previous press still holds the button is no press of its own (#822)"
)
def test_stop_while_the_close_press_is_held_stops_the_door(dry: Door) -> None:
    """#822: the Close reverses a door stopped mid-close, and a Stop 300 ms later, while the
    Close's 500 ms pulse still holds tx high, must reach the opener as a second press.
    """
    dry.durations(10, 10).open_limit(True).open_limit(False).wait(
        3000
    )  # closing, near 70 %
    dry.stop().wait(3000)
    assert dry.state == "STOPPED"
    m = dry.mark()
    dry.close().wait(300).stop().wait(OPEN_ARRIVAL_MS + 1000)
    presses = opener_presses(dry, m)
    assert len(presses) == 2, dry.trace(m)
    assert single_button_opener_stopped_mid_close(dry, presses) == "STOPPED", dry.trace(
        m
    )
    assert dry.state == "STOPPED", dry.trace(m)


def test_stop_after_the_close_press_released_stops_the_door(dry: Door) -> None:
    """The control for #822: a Stop 550 ms after the Close, once its pulse has released, is a
    second press and stops the door.
    """
    dry.durations(10, 10).open_limit(True).open_limit(False).wait(
        3000
    )  # closing, near 70 %
    dry.stop().wait(3000)
    m = dry.mark()
    dry.close().wait(550).stop().wait(OPEN_ARRIVAL_MS + 1000)
    presses = opener_presses(dry, m)
    assert len(presses) == 2, dry.trace(m)
    assert single_button_opener_stopped_mid_close(dry, presses) == "STOPPED", dry.trace(
        m
    )
    assert dry.state == "STOPPED", dry.trace(m)


def test_close_alone_runs_the_door_stopped_mid_close_to_open(dry: Door) -> None:
    """The model's other end: with no second press, the reversed door reaches the open limit."""
    dry.durations(10, 10).open_limit(True).open_limit(False).wait(
        3000
    )  # closing, near 70 %
    dry.stop().wait(3000)
    m = dry.mark()
    dry.close().wait(OPEN_ARRIVAL_MS + 1000)
    presses = opener_presses(dry, m)
    assert len(presses) == 1, dry.trace(m)
    assert single_button_opener_stopped_mid_close(dry, presses) == "OPEN", dry.trace(m)
    assert dry.state == "OPEN", dry.trace(m)
