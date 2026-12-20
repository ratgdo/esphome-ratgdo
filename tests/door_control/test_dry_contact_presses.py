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
# How long after the first press a test waits for the rest of the command's presses, before
# running the model: past any spacing between presses, well short of the door's arrival
PRESSES_SETTLE_MS = 2000
# The same for Close at a door stopped mid-close, which presses up, stop and then down once the
# stopped door has settled
CLOSE_PLAN_SETTLE_MS = 6000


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


def drive_limits(d: Door, moves: list[tuple[int, str]], until: int) -> None:
    """Run the harness clock to `until`, setting each limit switch at the time the modelled door
    reaches it, and releasing it when the door leaves, so the harness and the model agree.
    """
    for t, state in moves:
        at_limit = state in ("OPEN", "CLOSED")
        assert not at_limit or t >= d.now, (
            f"arrival at {t} ms is already past ({d.now} ms)"
        )
        d.wait(max(t - d.now, 0))
        if at_limit:
            (d.open_limit if state == "OPEN" else d.close_limit)(True)
        if state in ("OPENING", "CLOSING") and d.state in ("OPEN", "CLOSED"):
            d.open_limit(False).close_limit(False)
    d.wait(until - d.now)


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
    dry.close().wait(300).stop().wait(PRESSES_SETTLE_MS - 300)
    presses = opener_presses(dry, m)
    assert len(presses) == 2, dry.trace(m)
    assert presses[1] - presses[0] < OPEN_ARRIVAL_MS, dry.trace(m)
    until = presses[0] + OPEN_ARRIVAL_MS + 1000
    moves = single_button_opener(presses, until=until)
    assert moves == [(presses[0], "OPENING"), (presses[1], "STOPPED")], dry.trace(m)
    drive_limits(dry, moves, until)
    assert dry.state == "STOPPED", dry.trace(m)


def test_stop_after_the_close_press_released_stops_the_door(dry: Door) -> None:
    """The control for #822: a Stop 550 ms after the Close, once its pulse has released, is a
    second press and stops the door before it reaches the open limit.
    """
    stopped_mid_close(dry)
    m = dry.mark()
    dry.close().wait(550).stop().wait(PRESSES_SETTLE_MS - 550)
    presses = opener_presses(dry, m)
    assert len(presses) == 2, dry.trace(m)
    assert presses[1] - presses[0] < OPEN_ARRIVAL_MS, dry.trace(m)
    until = presses[0] + OPEN_ARRIVAL_MS + 1000
    moves = single_button_opener(presses, until=until)
    assert moves == [(presses[0], "OPENING"), (presses[1], "STOPPED")], dry.trace(m)
    drive_limits(dry, moves, until)
    assert dry.state == "STOPPED", dry.trace(m)


def test_close_runs_the_door_stopped_mid_close_to_closed(dry: Door) -> None:
    """The model's other end: Close at a door stopped mid-close is three presses, up, stop and
    down, and the door reaches the closed limit.
    """
    stopped_mid_close(dry)
    m = dry.mark()
    dry.close().wait(CLOSE_PLAN_SETTLE_MS)
    presses = opener_presses(dry, m)
    assert len(presses) == 3, dry.trace(m)
    # Past the longest close, from the open limit
    until = presses[2] + TRAVEL_MS + SOFT_STOP_MS + 1000
    moves = single_button_opener(presses, until=until)
    assert [state for _, state in moves] == [
        "OPENING",
        "STOPPED",
        "CLOSING",
        "CLOSED",
    ], dry.trace(m)
    drive_limits(dry, moves, until)
    assert dry.state == "CLOSED", dry.trace(m)
    # The close limit went on when the modelled door arrived, not after the whole wait
    closed = [e.t for e in dry.since(m, "state") if e.text == "CLOSED"]
    assert closed == [moves[-1][0]], dry.trace(m)
