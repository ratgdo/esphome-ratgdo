"""Dry contact without an encoder, against a modelled single-button opener: every command is a
pulse on the one button output (tx), and the opener only counts a press when the line rises after
being released. Tests marked known_bug are cases main gets wrong, written as the behaviour wanted.
"""

from __future__ import annotations

from .door import (
    CLOSE_PLAN_SETTLE_MS,
    PRESS_MS,
    PRESS_RELEASE_MS,
    WRONG_WAY_MAX_MS,
    Door,
    known_bug,
    opener_presses,
    set_up,
)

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
# The longest move: from the open limit to the closed one, slowdown included
FULL_CLOSE_MS = TRAVEL_MS + SOFT_STOP_MS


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


def run_to_rest(d: Door, mark: int) -> list[tuple[int, str]]:
    """Run the modelled opener on the presses since mark, until a second past the open arrival of
    the first, driving the limit switches; returns the model's moves.
    """
    presses = opener_presses(d, mark)
    until = presses[0] + OPEN_ARRIVAL_MS + 1000
    moves = single_button_opener(presses, until=until)
    drive_limits(d, moves, until)
    return moves


def test_opener_model_reverses_at_the_limit() -> None:
    """The model: a press after the door reached the open limit starts it closing, it does not
    stop it.
    """
    assert single_button_opener([7000, 12200], until=20000) == [
        (7000, "OPENING"),
        (7000 + OPEN_ARRIVAL_MS, "OPEN"),
        (12200, "CLOSING"),
    ]


# When a press that waited for the one before it goes out: that press's release, then the gap
NEXT_PRESS_MS = PRESS_MS + PRESS_RELEASE_MS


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
    moves = run_to_rest(dry, m)
    assert moves == [(presses[0], "OPENING"), (presses[1], "STOPPED")], dry.trace(m)
    assert dry.state == "STOPPED", dry.trace(m)


def test_stop_after_the_close_press_released_stops_the_door(dry: Door) -> None:
    """The control for #822: a Stop once the Close's pulse has released and the line has been
    low PRESS_RELEASE_MS is a second press and stops the door before it reaches the open limit.
    """
    stopped_mid_close(dry)
    m = dry.mark()
    dry.close().wait(NEXT_PRESS_MS).stop().wait(PRESSES_SETTLE_MS - NEXT_PRESS_MS)
    presses = opener_presses(dry, m)
    assert len(presses) == 2, dry.trace(m)
    assert presses[1] - presses[0] < OPEN_ARRIVAL_MS, dry.trace(m)
    moves = run_to_rest(dry, m)
    assert moves == [(presses[0], "OPENING"), (presses[1], "STOPPED")], dry.trace(m)
    assert dry.state == "STOPPED", dry.trace(m)


def test_close_runs_the_door_stopped_mid_close_to_closed(dry: Door) -> None:
    """The model's other end: Close at a door stopped mid-close is three presses, up, stop and
    down, and the door reaches the closed limit.
    """
    stopped_mid_close(dry)
    m = dry.mark()
    start = dry.now
    dry.close().wait(CLOSE_PLAN_SETTLE_MS)
    presses = opener_presses(dry, m)
    assert len(presses) == 3, dry.trace(m)
    assert presses[0] == start, dry.trace(m)
    assert presses[1] - presses[0] <= WRONG_WAY_MAX_MS, dry.trace(m)
    until = presses[2] + FULL_CLOSE_MS + 1000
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


def tx_writes(d: Door, mark: int, start: int) -> list[tuple[int, str]]:
    """The button output's writes since mark, as (ms after start, level)."""
    return [
        (e.t - start, e.text.split(" ")[1])
        for e in d.pins(mark)
        if e.text.startswith("tx ")
    ]


def test_command_while_a_press_is_held_goes_out_after_the_release(dry: Door) -> None:
    """#822: a Stop 300 ms into the Close's press waits for the release, then goes out as a press
    of its own once the button output has been low PRESS_RELEASE_MS.
    """
    stopped_mid_close(dry)
    m = dry.mark()
    start = dry.now
    dry.close().wait(300).stop().wait(PRESSES_SETTLE_MS - 300)
    assert dry.actions(m) == ["TOGGLE", "STOP"], dry.trace(m)
    assert tx_writes(dry, m, start) == [
        (0, "1"),
        (PRESS_MS, "0"),
        (NEXT_PRESS_MS, "1"),
        (NEXT_PRESS_MS + PRESS_MS, "0"),
    ], dry.trace(m)


def test_a_hang_releases_the_outputs_only_during_a_press(dry: Door) -> None:
    """On an ESP8266 the timer that releases the outputs in a hang runs from the press to its release,
    and again for the press that waited.
    """
    stopped_mid_close(dry)
    assert not dry.line_release_armed
    dry.close().wait(300).stop()
    assert dry.line_release_armed
    dry.wait(PRESS_MS - 300)
    assert not dry.line_release_armed
    dry.wait(PRESS_RELEASE_MS)
    assert dry.line_release_armed
    dry.wait(PRESS_MS)
    assert not dry.line_release_armed


def test_three_commands_in_one_press_send_only_the_last(dry: Door) -> None:
    """The last press wins: a Toggle while a Stop waits for the Close's press replaces the Stop,
    so the opener sees the Close and the Toggle, not the whole sequence.
    """
    stopped_mid_close(dry)
    m = dry.mark()
    start = dry.now
    dry.close().wait(100).stop().wait(100).toggle().wait(PRESSES_SETTLE_MS - 200)
    assert dry.actions(m) == ["TOGGLE", "TOGGLE"], dry.trace(m)
    assert tx_writes(dry, m, start) == [
        (0, "1"),
        (PRESS_MS, "0"),
        (NEXT_PRESS_MS, "1"),
        (NEXT_PRESS_MS + PRESS_MS, "0"),
    ], dry.trace(m)


def test_command_just_after_the_release_waits_for_the_gap(dry: Door) -> None:
    """A Stop 20 ms after the Close's press released goes out once the output has been low
    PRESS_RELEASE_MS, so the opener counts it as a new press.
    """
    stopped_mid_close(dry)
    m = dry.mark()
    start = dry.now
    dry.close().wait(PRESS_MS + 20).stop().wait(PRESSES_SETTLE_MS)
    assert dry.actions(m) == ["TOGGLE", "STOP"], dry.trace(m)
    # The opener counts both: the second rise comes OPENER_RELEASE_MS or more after the release
    assert opener_presses(dry, m) == [start, start + NEXT_PRESS_MS], dry.trace(m)
    assert tx_writes(dry, m, start) == [
        (0, "1"),
        (PRESS_MS, "0"),
        (NEXT_PRESS_MS, "1"),
        (NEXT_PRESS_MS + PRESS_MS, "0"),
    ], dry.trace(m)


def test_command_after_the_release_goes_out_at_once(dry: Door) -> None:
    """The control for #822: a Stop a second after an Open goes out at once, as a press of its
    own. It starts with Open, which is one press at this door; a Close here is three presses
    (#806), whose own stop would already be out by then.
    """
    stopped_mid_close(dry)
    m = dry.mark()
    start = dry.now
    dry.open().wait(1000).stop().wait(PRESSES_SETTLE_MS)
    assert dry.actions(m) == ["OPEN", "STOP"], dry.trace(m)
    assert tx_writes(dry, m, start) == [
        (0, "1"),
        (PRESS_MS, "0"),
        (1000, "1"),
        (1000 + PRESS_MS, "0"),
    ], dry.trace(m)


def test_close_plan_press_after_a_late_release_waits_for_the_gap(dry: Door) -> None:
    """Close at a door stopped mid-close: when the main loop runs late and the first press is
    released only at 699 ms, the plan's next press still waits until the output has been low
    PRESS_RELEASE_MS, so the opener counts it.
    """
    stopped_mid_close(dry)
    m = dry.mark()
    start = dry.now
    dry.close().wait(PRESS_MS - 1).stall(200).wait(PRESSES_SETTLE_MS)
    released = PRESS_MS + 199
    assert tx_writes(dry, m, start)[:4] == [
        (0, "1"),
        (released, "0"),
        (released + PRESS_RELEASE_MS, "1"),
        (released + PRESS_RELEASE_MS + PRESS_MS, "0"),
    ], dry.trace(m)
    assert opener_presses(dry, m) == [
        start,
        start + released + PRESS_RELEASE_MS,
    ], dry.trace(m)


def test_toggle_replacing_a_waiting_stop_tracks_the_door(dry: Door) -> None:
    """Close, Stop and Toggle inside the Close's press: the Toggle replaces the waiting Stop, so
    the opener sees two presses and stops the door; ratgdo reports what the door did.
    """
    stopped_mid_close(dry)
    m = dry.mark()
    dry.close().wait(100).stop().wait(100).toggle().wait(PRESSES_SETTLE_MS - 200)
    moves = run_to_rest(dry, m)
    assert [state for _, state in moves] == ["OPENING", "STOPPED"], dry.trace(m)
    assert dry.states(m) == ["OPENING", "STOPPED"], dry.trace(m)


def test_toggle_calling_off_a_waiting_toggle_tracks_the_door(dry: Door) -> None:
    """Three Toggles inside the first one's press: the third calls the waiting second off, so the
    opener sees one press and the door runs to the open limit, as ratgdo reports.
    """
    stopped_mid_close(dry)
    m = dry.mark()
    dry.toggle().wait(100).toggle().wait(100).toggle().wait(PRESSES_SETTLE_MS - 200)
    moves = run_to_rest(dry, m)
    assert [state for _, state in moves] == ["OPENING", "OPEN"], dry.trace(m)
    assert dry.states(m) == ["OPENING", "OPEN"], dry.trace(m)


def test_open_replacing_a_waiting_stop_tracks_the_door(dry: Door) -> None:
    """Close, Stop and Open inside the Close's press: the Open calls the waiting Stop off and the
    door, already opening, runs on to the open limit with no further press.
    """
    stopped_mid_close(dry)
    m = dry.mark()
    dry.close().wait(100).stop().wait(100).open().wait(PRESSES_SETTLE_MS - 200)
    moves = run_to_rest(dry, m)
    assert [state for _, state in moves] == ["OPENING", "OPEN"], dry.trace(m)
    assert dry.states(m) == ["OPENING", "OPEN"], dry.trace(m)


def test_called_off_stop_keeps_the_position_estimate_moving(dry: Door) -> None:
    """A Stop called off before it went out never stopped the door: the position estimate keeps
    following the move. At the estimate's update 1 s after the Close, a 10 s door that left 70 %
    open is at 80 %.
    """
    stopped_mid_close(dry)
    dry.close().wait(100).stop().wait(100).open().wait(800)
    assert abs(dry.door_position - 0.8) <= 0.001, dry.trace()


def closing_from_open(d: Door) -> int:
    """A 10 s door at the open limit: Close, and the limit releases 50 ms later, where the
    estimate starts. Returns when the limit released.
    """
    d.durations(10, 10).open_limit(True).wait(1000)
    d.close().wait(50).open_limit(False)
    return d.now


def test_close_calling_off_a_waiting_stop_keeps_the_estimate_on_the_door(
    dry: Door,
) -> None:
    """A Stop inside the Close's press waits for the release, and a Close calls it off: the door
    never stopped, so at the estimate's update 2 s after the limit released it reads 80 %.
    """
    left = closing_from_open(dry)
    dry.wait(50).stop().wait(300).close()
    dry.wait(left + 2000 - dry.now)
    assert dry.state == "CLOSING", dry.trace()
    assert abs(dry.door_position - 0.8) <= 0.011, dry.trace()


def test_open_replacing_a_waiting_stop_stops_where_its_press_went_out(
    dry: Door,
) -> None:
    """A Stop inside the Close's press waits, and an Open replaces it: on the single button the
    Open is the press that stops the moving door, when it goes out after the release gap. The
    door stops there, 550 ms after the limit released (94.5 % open), not where the Stop was asked.
    """
    left = closing_from_open(dry)
    m = dry.mark()
    dry.wait(50).stop().wait(300).open().wait(PRESSES_SETTLE_MS + 1000)
    out = left - 50 + NEXT_PRESS_MS
    assert opener_presses(dry, m) == [out], dry.trace(m)
    assert dry.state == "STOPPED", dry.trace(m)
    assert abs(dry.door_position - (1 - (out - left) / 10000)) <= 0.001, dry.trace(m)


def stopped_near_open(d: Door) -> Door:
    """A 10 s door closing from the open limit, stopped 200 ms later (98 % open) and settled."""
    d.durations(10, 10).open_limit(True).open_limit(False).wait(200)
    return d.stop().wait(3000)


def test_waiting_stop_is_dropped_when_the_door_reaches_the_limit(dry: Door) -> None:
    """A Stop waiting behind the Close's press is dropped when the open limit turns on before it
    goes out: the door is at rest, and a press now would start it closing.
    """
    assert stopped_near_open(dry).state == "STOPPED"
    m = dry.mark()
    start = dry.now
    # The Close reverses the door, 2 % from the top: it reaches the open limit in its slowdown
    dry.close().wait(100).stop().wait(200).open_limit(True).wait(PRESSES_SETTLE_MS)
    assert opener_presses(dry, m) == [start], dry.trace(m)
    assert dry.state == "OPEN", dry.trace(m)


def test_waiting_open_is_dropped_when_the_open_limit_turns_on(dry: Door) -> None:
    """An Open waiting behind a Close's press goes through the limit check again when it would go
    out: with the open limit on by then it sends nothing, and the line is free, so a later Close
    goes out when it comes.
    """
    dry.discrete_pins().durations(10, 10).close_limit(True).wait(1000).open().wait(200)
    dry.close_limit(False).wait(9600).stop().wait(3000)
    m = dry.mark()
    start = dry.now
    dry.close().wait(100).open().wait(200).open_limit(True).wait(
        PRESSES_SETTLE_MS - 300
    )
    assert tx_writes(dry, m, start) == [(0, "1"), (PRESS_MS, "0")], dry.trace(m)
    m = dry.mark()
    later = dry.now
    dry.close().wait(PRESSES_SETTLE_MS)
    assert tx_writes(dry, m, later) == [(0, "1"), (PRESS_MS, "0")], dry.trace(m)


def test_waiting_press_switches_the_discrete_outputs(dry: Door) -> None:
    """With the discrete outputs fitted, a Close waiting behind an Open's press releases the open
    output with tx at PRESS_MS, then drives the close output with tx after the gap.
    """
    dry.discrete_pins()
    m = dry.mark()
    start = dry.now
    dry.open().wait(100).close().wait(PRESSES_SETTLE_MS)
    assert [(e.t - start, e.text) for e in dry.pins(m)] == [
        (0, "open 1"),
        (0, "tx 1"),
        (PRESS_MS, "open 0"),
        (PRESS_MS, "tx 0"),
        (NEXT_PRESS_MS, "close 1"),
        (NEXT_PRESS_MS, "tx 1"),
        (NEXT_PRESS_MS + PRESS_MS, "close 0"),
        (NEXT_PRESS_MS + PRESS_MS, "tx 0"),
    ], dry.trace(m)


def test_called_off_press_from_a_stop_leaves_the_door_stopped(dry: Door) -> None:
    """A closing door: Stop, then Toggle and Toggle inside the Stop's press. The first Toggle
    would restart the stopped door, the second calls it off, so only the Stop reaches the opener:
    the door stops at 70 % open, and ratgdo reports it stopped there.
    """
    dry.durations(10, 10).open_limit(True).open_limit(False).wait(3000)
    m = dry.mark()
    start = dry.now
    dry.stop().wait(100).toggle().wait(100).toggle().wait(PRESSES_SETTLE_MS + 1000)
    assert opener_presses(dry, m) == [start], dry.trace(m)
    assert dry.state == "STOPPED", dry.trace(m)
    assert dry.door_position == 0.7, dry.trace(m)


def test_called_off_stop_at_the_estimates_end_keeps_it_there(dry: Door) -> None:
    """The Close reverses a door stopped 2 % from the top; its estimate reaches the end while the
    opener slows into the limit. A Stop called off then leaves the estimate at the end rather
    than running it the wrong way.
    """
    stopped_near_open(dry)
    dry.close().wait(300).stop().wait(100).open().wait(1000)
    assert dry.door_position == 1.0, dry.trace()


def test_called_off_discrete_reversal_sends_the_replacement(dry: Door) -> None:
    """Discrete outputs, a door stopped mid-close: Close, then Open and Open inside the Close's
    press. The second Open calls the first off and goes out in its place, reversing the door, as
    ratgdo reports.
    """
    stopped_mid_close(dry.discrete_pins())
    m = dry.mark()
    start = dry.now
    dry.close().wait(100).open().wait(100).open().wait(PRESSES_SETTLE_MS - 200)
    assert dry.actions(m) == ["CLOSE", "OPEN"], dry.trace(m)
    assert opener_presses(dry, m) == [start, start + NEXT_PRESS_MS], dry.trace(m)
    assert dry.state == "OPENING", dry.trace(m)


def test_called_off_discrete_reversal_leaves_the_close_estimate_running(
    dry: Door,
) -> None:
    """Discrete outputs, a 10 s door stopped at 70 %: Close, Open 100 ms later inside the Close's
    press, then Close 390 ms after that. The Close calls the waiting Open off before it goes out,
    so the Open leaves no trace: the door reads CLOSING throughout, and its estimate runs on from
    the 70 % the Close started at, 10 % a second.
    """
    stopped_mid_close(dry.discrete_pins())
    m = dry.mark()
    dry.close().wait(100).open().wait(390).close().wait(1010)
    assert [e.text for e in dry.since(m, "state")] == ["CLOSING"], dry.trace(m)
    assert abs(dry.door_position - 0.55) <= 0.001, dry.trace(m)


def test_stop_sent_as_a_waited_press_goes_out_waits_behind_it(dry: Door) -> None:
    """Discrete outputs, a 10 s door stopped at 70 %: Close, then Open 100 ms later inside the
    Close's press. When the Open goes out it publishes OPENING, and a subscriber sends a Stop
    right then. The Stop is the last press: it waits behind the Open and goes out after it.
    """
    stopped_mid_close(dry.discrete_pins())
    m = dry.mark()
    dry.close().stop_on("OPENING").wait(100).open().wait(3000)
    acts = dry.since(m, "action")
    assert [e.text for e in acts] == ["CLOSE", "OPEN", "STOP"], dry.trace(m)
    assert acts[2].t - acts[1].t == NEXT_PRESS_MS, dry.trace(m)


def test_waiting_stop_that_reverses_reads_opening_when_it_goes_out(dry: Door) -> None:
    """Discrete outputs, Press while closing at Reverses, a 10 s door stopped at 70 %: Close, then
    Stop 100 ms later inside the Close's press. The Stop waits for the Close's release; when it
    goes out it reverses the closing door, so the door reads OPENING from then and nothing waits
    for it to come to rest: an Open after it sends nothing.
    """
    stopped_mid_close(dry.discrete_pins()).press_while_closing("Reverses")
    m = dry.mark()
    start = dry.now
    dry.close().wait(100).stop().wait(1000)
    assert dry.actions(m) == ["CLOSE", "STOP"], dry.trace(m)
    assert dry.states(m) == ["CLOSING", "OPENING"], dry.trace(m)
    assert dry.since(m, "state")[1].t - start == NEXT_PRESS_MS, dry.trace(m)
    m = dry.mark()
    dry.open().wait(3000)
    assert dry.actions(m) == [], dry.trace(m)


def test_waiting_position_stop_that_reverses_drops_the_move(dry: Door) -> None:
    """Discrete outputs, Press while closing at Reverses, a 10 s door stopped at 70 %: Close, then a
    move to 20 % 100 ms later inside the Close's press. Its Stop waits for the Close's release and
    reverses the closing door when it goes out, so the move is dropped as one a press would send
    the other way.
    """
    stopped_mid_close(dry.discrete_pins()).press_while_closing("Reverses")
    m = dry.mark()
    dry.close().wait(100).position(0.2).wait(5000)
    assert dry.actions(m) == ["CLOSE", "STOP"], dry.trace(m)
    assert dry.states(m) == ["CLOSING", "OPENING"], dry.trace(m)
    assert dry.logs("not moving to position 0.20", m), dry.trace(m)


def test_stop_sent_when_a_reversing_stop_reads_opening_stops_the_door(
    dry: Door,
) -> None:
    """Press while closing at Reverses, a 10 s door closing from the open limit: a Stop reverses
    it, and a subscriber sends another Stop as it reads OPENING. That Stop waits for the first's
    release, goes out, and the door settles to STOPPED.
    """
    dry.durations(10, 10).press_while_closing("Reverses")
    dry.open_limit(True).open_limit(False).wait(3000)  # closing, about 70 %
    m = dry.mark()
    dry.stop_on("OPENING").stop().wait(4000)
    acts = dry.since(m, "action")
    assert [e.text for e in acts] == ["STOP", "STOP"], dry.trace(m)
    assert acts[1].t - acts[0].t == NEXT_PRESS_MS, dry.trace(m)
    assert dry.states(m) == ["OPENING", "STOPPED"], dry.trace(m)


def opening(d: Door) -> Door:
    """A 10 s door on its way up from the closed limit."""
    d.durations(10, 10).close_limit(True).close_limit(False)
    set_up(d, d.state == "OPENING")
    return d


@known_bug(
    "The Close sends a Stop first, which starts the door down, and its own press stops it there"
)
def test_a_close_just_after_the_door_opened_closes_it(dry: Door) -> None:
    """The door is at its limit 9.5 s into the move. The switch, which the board YAMLs filter for
    500 ms, would report it at 10 s, but the press at 9.7 s sends the door off again.
    A fix that holds the Close until the switch reports has to add that report here.
    """
    opening(dry).wait(9700)
    m = dry.mark()
    dry.close().wait(5000)
    presses = opener_presses(dry, m)
    moves = single_button_opener(presses, until=dry.now + FULL_CLOSE_MS, position=1.0)
    assert moves[-1][1] == "CLOSED", dry.trace(m)


@known_bug("The state stays OPENING until a limit switch or a command changes it")
def test_a_door_stopped_by_its_remote_does_not_stay_opening(dry: Door) -> None:
    # A remote stopped it on the way: ratgdo sees neither that press nor the open limit
    opening(dry).wait(60_000)
    assert dry.state != "OPENING", dry.trace()


@known_bug("An Open is not sent to a door that reads OPENING")
def test_an_open_after_a_remote_stopped_the_door_is_sent(dry: Door) -> None:
    opening(dry).wait(60_000)  # stopped on the way, as above
    m = dry.mark()
    dry.open().wait(5000)
    assert "OPEN" in dry.actions(m), dry.trace(m)
