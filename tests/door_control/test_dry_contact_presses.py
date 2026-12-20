"""Dry contact without an encoder, against a modelled single-button opener: every command is a
pulse on the one button output (tx), and the opener only counts a press when the line rises after
being released. Tests marked known_bug are cases main gets wrong, written as the behaviour wanted.
"""

from __future__ import annotations

from .door import Door, known_bug

# How long the line must be low before the opener counts the next rise as a new press; on the
# bench a Stop 50 ms after the previous press released counted
OPENER_RELEASE_MS = 50
# Full travel at full speed, and the soft-stop slowdown into either limit on top of it
TRAVEL_MS = 10000
SOFT_STOP_MS = 2000
# Where the tests stop the door mid-close, as a share of the travel open
STOPPED_AT = 0.7
# From there to the open limit: 3 s at full speed, then the slowdown (the bench door arrives about
# 5 s after the press)
OPEN_ARRIVAL_MS = round((1 - STOPPED_AT) * TRAVEL_MS) + SOFT_STOP_MS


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


def single_button_opener(
    presses: list[int], until: int, position: float = STOPPED_AT, last_up: bool = False
) -> list[tuple[int, str]]:
    """What a single-button opener does with the presses, up to `until`, as (time, state).

    A press while moving stops the door; a press at rest starts it the other way from its last
    move (down from the open limit, up from the closed one). A moving door reaches its limit
    (position is the share open) after the travel left plus the soft-stop slowdown, and rests
    there. By default it starts stopped mid-close.
    """
    moves: list[tuple[int, str]] = []
    direction = 0  # +1 opening, -1 closing, 0 at rest
    started = 0
    for t in [*presses, until]:
        left = position if direction < 0 else 1 - position
        arrives = started + round(left * TRAVEL_MS) + SOFT_STOP_MS
        if direction and arrives <= t:
            position = 1.0 if direction > 0 else 0.0
            moves.append((arrives, "OPEN" if direction > 0 else "CLOSED"))
            last_up, direction = direction > 0, 0
        if t == until:
            break
        if direction:
            travelled = min((t - started) / TRAVEL_MS, left)
            position += direction * travelled
            moves.append((t, "STOPPED"))
            last_up, direction = direction > 0, 0
            continue
        up = position == 0.0 or (position != 1.0 and not last_up)
        direction, started = (1 if up else -1), t
        moves.append((t, "OPENING" if up else "CLOSING"))
    return moves


def drive_limits(d: Door, moves: list[tuple[int, str]]) -> None:
    """Set the limit switches as the opener's moves did, in order, after the fact."""
    for _, state in moves:
        if state in ("OPEN", "CLOSED"):
            (d.open_limit if state == "OPEN" else d.close_limit)(True)
        if state in ("OPENING", "CLOSING"):
            d.open_limit(False).close_limit(False)


def stopped_mid_close(d: Door) -> Door:
    """A 10 s door closing from the open limit, stopped near 70 % and settled to STOPPED."""
    d.durations(10, 10).open_limit(True).open_limit(False).wait(3000)
    return d.stop().wait(3000)


def test_opener_model_reverses_at_the_limit() -> None:
    """The model: a press after the door reached the open limit starts it closing, it does not
    stop it.
    """
    assert single_button_opener([7000, 12200], until=20000) == [
        (7000, "OPENING"),
        (7000 + OPEN_ARRIVAL_MS, "OPEN"),
        (12200, "CLOSING"),
    ]


@known_bug(
    "a Stop while the previous press still holds the button is no press of its own (#822)"
)
def test_stop_while_the_close_press_is_held_stops_the_door(dry: Door) -> None:
    """#822: the Close reverses a door stopped mid-close, and a Stop 300 ms later, while the
    Close's 500 ms pulse still holds tx high, must reach the opener as a second press, before
    the door reaches the open limit.
    """
    assert stopped_mid_close(dry).state == "STOPPED"
    m = dry.mark()
    dry.close().wait(300).stop().wait(OPEN_ARRIVAL_MS + 1000)
    presses = opener_presses(dry, m)
    assert len(presses) == 2, dry.trace(m)
    assert presses[1] - presses[0] < OPEN_ARRIVAL_MS, dry.trace(m)
    moves = single_button_opener(presses, until=dry.now)
    assert moves == [(presses[0], "OPENING"), (presses[1], "STOPPED")], dry.trace(m)
    drive_limits(dry, moves)
    assert dry.state == "STOPPED", dry.trace(m)


def test_stop_after_the_close_press_released_stops_the_door(dry: Door) -> None:
    """The control for #822: a Stop 550 ms after the Close, once its pulse has released, is a
    second press and stops the door before it reaches the open limit.
    """
    stopped_mid_close(dry)
    m = dry.mark()
    dry.close().wait(550).stop().wait(OPEN_ARRIVAL_MS + 1000)
    presses = opener_presses(dry, m)
    assert len(presses) == 2, dry.trace(m)
    assert presses[1] - presses[0] < OPEN_ARRIVAL_MS, dry.trace(m)
    moves = single_button_opener(presses, until=dry.now)
    assert moves == [(presses[0], "OPENING"), (presses[1], "STOPPED")], dry.trace(m)
    drive_limits(dry, moves)
    assert dry.state == "STOPPED", dry.trace(m)


def test_close_alone_runs_the_door_stopped_mid_close_to_open(dry: Door) -> None:
    """The model's other end: with no second press, the reversed door reaches the open limit."""
    stopped_mid_close(dry)
    m = dry.mark()
    dry.close().wait(OPEN_ARRIVAL_MS + 1000)
    presses = opener_presses(dry, m)
    assert len(presses) == 1, dry.trace(m)
    moves = single_button_opener(presses, until=dry.now)
    assert moves == [
        (presses[0], "OPENING"),
        (presses[0] + OPEN_ARRIVAL_MS, "OPEN"),
    ], dry.trace(m)
    drive_limits(dry, moves)
    assert dry.state == "OPEN", dry.trace(m)
