"""Security+ 2.0 packets with the real Secplus2Door: a door command is a press packet, then a
release packet 150 ms after the press went out, and a STATUS packet carries the door, light, lock,
obstruction and learn states. Records main's behaviour; test_secplus.py covers DoorControl on top."""

from __future__ import annotations

from collections.abc import Callable

import pytest

from .door import (
    CLOSE,
    DOOR_ACTION,
    GET_OPENINGS,
    OPEN,
    STATUS_QUERY_PACKET,
    STOP,
    TOGGLE,
    Door,
    press_packet,
    pressed,
    queue_ttc,
    release_packet,
    set_up,
    status_queries,
)


def paired_query(kind: int) -> str:
    return f"GET_PAIRED_DEVICES nibble={kind} byte1=0 byte2=0"


def test_status_packet_sets_every_state(sp2: Door) -> None:
    m = sp2.mark()
    sp2.sp2_status("CLOSED", light=True, lock=True, learn=True)
    assert sp2.states(m) == ["CLOSED"]
    assert sp2.reports(m) == [
        "light ON",
        "lock LOCKED",
        "obstruction CLEAR",
        "learn ACTIVE",
    ]


def test_status_packet_obstruction(sp2: Door) -> None:
    m = sp2.mark()
    sp2.sp2_status("OPEN", obstructed=True)
    assert "obstruction OBSTRUCTED" in sp2.reports(m)


def test_door_command_is_press_then_release(sp2: Door) -> None:
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    t0 = sp2.now
    sp2.open().wait(1000)
    assert sp2.timed_transmits(m, codes=False, start=t0) == [
        "0 DOOR_ACTION nibble=1 byte1=1 byte2=1",
        "150 DOOR_ACTION nibble=1 byte1=0 byte2=1",
    ]


def test_release_follows_the_press_once_it_is_sent(sp2: Door) -> None:
    """On a busy line the press waits; the release is timed from when the press went out."""
    sp2.sp2_status("OPEN").line_busy()
    m = sp2.mark()
    sp2.close().wait(500)
    assert sp2.transmits(m) == []
    sp2.free_line(1000)
    assert sp2.timed_transmits(m) == [
        "1500 DOOR_ACTION nibble=2 byte1=1 byte2=1 code=0",
        "1650 DOOR_ACTION nibble=2 byte1=0 byte2=1 code=0",
    ]


def test_toggle_while_a_stop_waits_replaces_it(sp2: Door) -> None:
    """A toggle sent while a STOP waits on a busy line takes its place: the last press wins."""
    sp2.sp2_status("OPENING").line_busy()
    m = sp2.mark()
    sp2.stop().toggle()
    sp2.line_busy(False).transmit().wait(1000)
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=2 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=2 byte1=0 byte2=1 code=0",
    ]
    m = sp2.mark()
    sp2.sp2_status("STOPPED").open().wait(1000)
    assert [t.split(" ")[-1] for t in sp2.transmits(m)] == ["code=1", "code=1"]


def test_press_and_release_share_a_rolling_code(sp2: Door) -> None:
    """The press does not advance the rolling code; the release does, for the next command."""
    m = sp2.mark()
    sp2.sp2_status("CLOSED").open().wait(1000)
    sp2.sp2_status("OPEN").obstruction_sensor().close().wait(1000)
    sp2.sp2_status("CLOSING").stop().wait(1000)
    assert [t.split(" ")[-1] for t in sp2.transmits(m)] == [
        "code=0",
        "code=0",
        "code=1",
        "code=1",
        "code=2",
        "code=2",
    ]


@pytest.mark.parametrize(
    ("send", "packet"),
    [
        (Door.light, "LIGHT nibble=1 byte1=0 byte2=0"),
        (Door.lock, "LOCK nibble=1 byte1=0 byte2=0"),
        (Door.query_status, STATUS_QUERY_PACKET),
    ],
    ids=["light", "lock", "status_query"],
)
def test_command_between_press_and_release_waits_for_the_release(
    sp2: Door, send: Callable[[Door], Door], packet: str
) -> None:
    """A light, lock or status packet sent in the 150 ms before a release goes out after it, so
    the press and release still share a rolling code."""
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    send(sp2.open().wait(50))
    sp2.wait(600)
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
        f"{packet} code=1",
    ]
    press, release = sp2.since(m, "tx")[:2]
    assert release.t - press.t == 150  # the release keeps its timing


def test_close_while_opening_sends_stop_then_close(sp2: Door) -> None:
    sp2.obstruction_sensor()  # an opener with sensors takes CLOSE
    sp2.sp2_status("OPENING")
    m = sp2.mark()
    sp2.close().wait(300).sp2_status("STOPPED").wait(500)
    assert [t.split(" ")[1] for t in sp2.transmits(m)] == [
        "nibble=3",
        "nibble=3",
        "nibble=0",
        "nibble=0",
    ]


def test_status_packet_clear_bits(sp2: Door) -> None:
    """#149, #132: the learn (byte2 bit 5), light (bit 1) and lock (bit 0) bits clear report
    INACTIVE, OFF and UNLOCKED, not UNKNOWN."""
    m = sp2.mark()
    sp2.sp2_status("OPEN")
    assert sp2.reports(m) == [
        "light OFF",
        "lock UNLOCKED",
        "obstruction CLEAR",
        "learn INACTIVE",
    ]


@pytest.mark.parametrize(
    ("before", "after", "queries"),
    [
        pytest.param(("CLOSING", False), ("CLOSED", False), ["openings"], id="closed"),
        pytest.param(("OPENING", False), ("OPEN", False), [], id="opened"),
        pytest.param(
            ("CLOSED", True), ("CLOSED", False), ["paired_devices"], id="learn_ends"
        ),
        pytest.param(("CLOSED", False), ("CLOSED", True), [], id="learn_starts"),
        pytest.param(("CLOSED", False), ("CLOSED", False), [], id="repeated"),
    ],
)
def test_a_status_asks_for_the_counts_that_may_have_changed(
    sp2: Door, before: tuple[str, bool], after: tuple[str, bool], queries: list[str]
) -> None:
    sp2.sp2_status(before[0], learn=before[1])
    m = sp2.mark()
    sp2.sp2_status(after[0], learn=after[1])
    kinds = [e.kind for e in sp2.since(m) if e.kind.startswith("query_")]
    assert kinds == [f"query_{query}" for query in queries], sp2.trace(m)


def test_the_first_status_asks_for_the_paired_devices(sp2: Door) -> None:
    """The hub does not know the learn state yet, so a first INACTIVE counts as a change."""
    sp2.sp2_status("OPEN", learn=False)
    kinds = [e.kind for e in sp2.since(0) if e.kind.startswith("query_")]
    assert kinds == ["query_paired_devices"], sp2.trace()


def test_every_command_kind_on_a_busy_line_goes_out_spaced(sp2: Door) -> None:
    """Commands on a busy line all go out, 150 ms apart, with consecutive codes."""
    sp2.line_busy()
    m = sp2.mark()
    sp2.light().lock().query_status().sp2_command(GET_OPENINGS)
    assert sp2.transmits(m) == []
    sp2.free_line(1000)
    assert sp2.timed_transmits(m) == [
        "1000 LIGHT nibble=1 byte1=0 byte2=0 code=0",
        "1150 LOCK nibble=1 byte1=0 byte2=0 code=1",
        f"1300 {STATUS_QUERY_PACKET} code=2",
        "1450 GET_OPENINGS nibble=0 byte1=0 byte2=0 code=3",
        f"1951 {STATUS_QUERY_PACKET} code=4",  # the light's
    ]


def test_release_is_timed_from_a_press_that_waited(sp2: Door) -> None:
    """A press that waited for its gap times its release from when it went out."""
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    sp2.lock().wait(10).open().wait(1000)
    assert sp2.timed_transmits(m) == [
        "1000 LOCK nibble=1 byte1=0 byte2=0 code=0",
        "1150 DOOR_ACTION nibble=1 byte1=1 byte2=1 code=1",
        "1300 DOOR_ACTION nibble=1 byte1=0 byte2=1 code=1",
    ]


def test_two_commands_between_press_and_release_follow_the_release(sp2: Door) -> None:
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(20).lock().wait(20).query_status().wait(1000)
    assert sp2.timed_transmits(m) == [
        "1000 DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "1150 DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
        "1300 LOCK nibble=1 byte1=0 byte2=0 code=1",
        f"1450 {STATUS_QUERY_PACKET} code=2",
    ]


def test_release_on_a_busy_line_still_goes_out_first(sp2: Door) -> None:
    """A collision on the release keeps it at the head: the command queued behind it waits."""
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(50).line_busy().lock().wait(300)
    assert sp2.transmits(m) == ["DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0"]
    sp2.free_line(1000)
    assert sp2.timed_transmits(m) == [
        "1000 DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "1350 DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
        "1500 LOCK nibble=1 byte1=0 byte2=0 code=1",
    ]


def test_release_dropped_by_a_stuck_line_uses_up_its_code(sp2: Door) -> None:
    """The opener saw the press's code: the first command after recovery takes the next one."""
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(50).line_busy().wait(10500)
    sp2.free_line(100).light().wait(300)
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "LIGHT nibble=1 byte1=0 byte2=0 code=1",
    ]


def test_queued_close_replaces_a_queued_open(sp2: Door) -> None:
    """A door command not yet sent is dropped for a newer one: the stale move never runs."""
    sp2.obstruction_sensor()  # an opener with sensors takes CLOSE
    sp2.sp2_status("STOPPED").line_busy()
    m = sp2.mark()
    sp2.open().close()
    sp2.free_line(1000)
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=0 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=0 byte1=0 byte2=1 code=0",
    ]


def test_queued_stop_replaces_a_queued_move(sp2: Door) -> None:
    sp2.sp2_status("STOPPED").line_busy()
    m = sp2.mark()
    sp2.open().sp2_status("OPENING").stop()
    sp2.free_line(1000)
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=3 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=3 byte1=0 byte2=1 code=0",
    ]


def test_two_queued_door_toggles_cancel(sp2: Door) -> None:
    sp2.sp2_status("STOPPED").line_busy()
    m = sp2.mark()
    sp2.toggle().toggle()
    assert sp2.actions(m) == ["TOGGLE"]
    sp2.free_line(1000)
    assert sp2.transmits(m) == []


def test_door_toggle_replaces_a_waiting_open(sp2: Door) -> None:
    sp2.sp2_status("STOPPED").line_busy()
    m = sp2.mark()
    sp2.open().toggle()
    sp2.free_line(1000)
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=2 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=2 byte1=0 byte2=1 code=0",
    ]


def test_stop_at_rest_cancels_a_queued_open(sp2: Door) -> None:
    """Stop calls off an Open still waiting on a busy line, though the door has not moved yet."""
    sp2.sp2_status("CLOSED").line_busy()
    m = sp2.mark()
    sp2.lock().open().stop()
    sp2.free_line(1000)
    assert sp2.transmits(m) == ["LOCK nibble=1 byte1=0 byte2=0 code=0"]
    assert sp2.logs("not moving", m) == []


def test_release_keeps_the_press_code_when_the_counter_moves(sp2: Door) -> None:
    """A sync that bumps the rolling code while a release waits does not change the release."""
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(50).line_busy().advance_code(60).wait(300)
    sp2.line_busy(False).transmit().lock().wait(1000)
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
        "LOCK nibble=1 byte1=0 byte2=0 code=61",
    ]


def test_stop_at_rest_calls_off_a_queued_move_to_position(sp2: Door) -> None:
    """A Stop at rest calls off a queued Open and the timer of its move to a position."""
    sp2.sp2_status("CLOSED").durations(20, 20).line_busy()
    sp2.position(0.5)
    m = sp2.mark()
    sp2.stop().free_line(11000)
    assert sp2.transmits(m) == []
    m = sp2.mark()
    sp2.open().wait(1000)
    assert sp2.transmits(m, codes=False) == [
        press_packet(OPEN),
        release_packet(OPEN),
    ]


def test_busy_line_wait_is_logged_once_at_debug(sp2: Door) -> None:
    """Each retry on a busy line is not logged: the wait's start is, once."""
    sp2.sp2_status("CLOSED").line_busy()
    m = sp2.mark()
    sp2.open().wait(3000)
    assert sp2.log_texts("Collision detected", m) == [
        "D Collision detected, waiting to send packet"
    ]


def test_wait_to_read_is_not_logged_as_a_collision(sp2: Door) -> None:
    """A packet waiting while received data is read first is no collision."""
    sp2.sp2_status("CLOSED").sp2_rx_flood("CLOSED")
    m = sp2.mark()
    sp2.open().wait(1000)
    sp2.sp2_rx_flood(None).wait(500)
    assert sp2.logs("Collision detected", m) == []


def test_busy_line_warning_starts_over_after_the_queue_empties(sp2: Door) -> None:
    """A collision long after the queue emptied without sending is a new wait, not a 10 s one."""
    sp2.sp2_status("CLOSED").line_busy()
    m = sp2.mark()
    sp2.open().wait(1000).stop().wait(10000)  # the Stop at rest calls the Open off
    sp2.light().wait(100)
    assert sp2.logs("Line busy for 10s", m) == []
    assert len(sp2.logs("Collision detected", m)) == 2


def test_door_command_between_press_and_release_follows_the_release(sp2: Door) -> None:
    """A press already sent keeps its release: a newer door command goes out after it."""
    sp2.sp2_status("STOPPED")
    m = sp2.mark()
    sp2.open().wait(50).sp2_status("OPENING").stop().wait(1000)
    assert sp2.timed_transmits(m) == [
        "1000 DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "1150 DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
        "1300 DOOR_ACTION nibble=3 byte1=1 byte2=1 code=1",
        "1450 DOOR_ACTION nibble=3 byte1=0 byte2=1 code=1",
    ]


def test_sync_queues_every_missing_query(sp2: Door) -> None:
    """A sync pass queues a query for each unknown value; the queue spaces them."""
    m = sp2.mark()
    assert sp2.sync_start().sync_pass()
    sp2.wait(2000)
    assert sp2.timed_transmits(m) == [
        f"1000 {STATUS_QUERY_PACKET} code=0",
        "1150 GET_OPENINGS nibble=0 byte1=0 byte2=0 code=1",
        *(
            f"{1300 + 150 * kind} {paired_query(kind)} code={kind + 2}"
            for kind in range(5)
        ),
    ]


def test_sync_retry_does_not_duplicate_queued_queries(sp2: Door) -> None:
    sp2.line_busy()
    m = sp2.mark()
    sp2.sync_pass()
    sp2.wait(500).sync_pass()
    sp2.free_line(2000)
    assert sp2.transmits(m, codes=False) == [
        STATUS_QUERY_PACKET,
        "GET_OPENINGS nibble=0 byte1=0 byte2=0",
        *(paired_query(kind) for kind in range(5)),
    ]


def test_sync_asks_for_paired_devices_while_openings_reads_zero(sp2: Door) -> None:
    """A door never opened reports 0 openings; the paired counts are still asked for."""
    sp2.sp2_status("CLOSED").openings(0)
    m = sp2.mark()
    sp2.sync_pass()
    sp2.wait(1000)
    assert sp2.transmits(m, codes=False) == [
        "GET_OPENINGS nibble=0 byte1=0 byte2=0",
        *(paired_query(kind) for kind in range(5)),
    ]


def answer_sync(sp2: Door) -> None:
    sp2.sp2_status("CLOSED").openings(12)
    for kind in range(5):
        sp2.paired(kind, 1)


@pytest.mark.parametrize("kind", range(5))
def test_sync_asks_only_for_the_paired_count_still_unknown(
    sp2: Door, kind: int
) -> None:
    answer_sync(sp2)
    sp2.paired(kind, 0xFF)  # reads as unknown
    m = sp2.mark()
    assert sp2.sync_pass()
    sp2.wait(1000)
    assert sp2.transmits(m, codes=False) == [paired_query(kind)]


def test_sync_the_opener_answers_keeps_the_rolling_code(sp2: Door) -> None:
    """When the opener answers, the code is fine: nothing to jump."""
    m = sp2.mark()
    sp2.sync_start().sync_pass()
    sp2.wait(1500)
    answer_sync(sp2)
    assert not sp2.sync_pass()
    assert sp2.transmits(m)[0] == f"{STATUS_QUERY_PACKET} code=0"
    assert sp2.logs("rolling code", m) == []


def test_a_finished_sync_asks_for_the_battery_once(sp2: Door) -> None:
    """No sync waits for its answer: an opener without a battery may never give one."""
    sp2.sync_start().sync_pass()
    sp2.wait(1500)
    answer_sync(sp2)
    m = sp2.mark()
    assert not sp2.sync_pass()
    sp2.wait(5000)
    assert sp2.transmits(m, codes=False) == ["GET_BATTERY nibble=5 byte1=0 byte2=0"]


def test_an_unanswered_battery_query_keeps_the_code_in_the_next_sync(sp2: Door) -> None:
    answer_sync(sp2.sync_start())
    assert not sp2.sync_pass()
    m = sp2.wait(5000).mark()
    assert not sp2.sync_pass()
    assert sp2.logs("rolling code", m) == []


def test_no_battery_query_without_an_entity(sp2_no_ttc_values: Door) -> None:
    answer_sync(sp2_no_ttc_values.sync_start())
    m = sp2_no_ttc_values.mark()
    assert not sp2_no_ttc_values.sync_pass()
    sp2_no_ttc_values.wait(1000)
    assert sp2_no_ttc_values.transmits(m) == []


def test_unanswered_sync_moves_the_code_on_once_before_the_retry(sp2: Door) -> None:
    """An unanswered sync jumps the code by 60 once, before the retry's queries."""
    sp2.sync_start().sync_pass()
    sp2.wait(1500)
    m = sp2.mark()
    sp2.sync_pass()
    sp2.wait(1500)
    sp2.sync_pass()
    sp2.wait(1500)
    sent = sp2.transmits(m)
    assert sent[0] == f"{STATUS_QUERY_PACKET} code=67"
    assert sent[7] == f"{STATUS_QUERY_PACKET} code=74"
    assert sp2.log_texts("rolling code", m) == ["W Sync unanswered, rolling code +60"]


def test_sync_query_sent_late_counts_at_the_third_pass(sp2: Door) -> None:
    """The passes are 750 ms apart, but the first query can go out 1 ms after its pass: it is
    1499 ms old at the third one, which moves the code on. The second pass is too early."""
    start = sp2.now
    sp2.sync_start().sync_pass()
    m = sp2.mark()
    sp2.stall(1).wait(749).sync_pass()
    sent = sp2.timed_transmits(m, start=start)
    set_up(sp2, sent[0] == f"1 {STATUS_QUERY_PACKET} code=0")
    assert sp2.log_texts("rolling code", m) == []
    sp2.wait(750).sync_pass()
    assert sp2.log_texts("rolling code", m) == ["W Sync unanswered, rolling code +60"]


def test_sync_query_held_back_waits_for_its_answer(sp2: Door) -> None:
    """A first query 350 ms late is 1150 ms old at the third pass: the opener's answer, after
    about 1.1 s, may still be on its way. Only the fourth pass moves the code on."""
    sp2.sync_start().sync_pass()
    m = sp2.mark()
    sp2.stall(350).wait(400).sync_pass()
    sp2.wait(750).sync_pass()
    assert sp2.log_texts("rolling code", m) == []
    sp2.wait(750).sync_pass()
    assert sp2.log_texts("rolling code", m) == ["W Sync unanswered, rolling code +60"]


def test_sync_answered_once_keeps_the_code_when_a_later_query_is_not(
    sp2: Door,
) -> None:
    """One reply in a sync shows the opener takes the code: a later silence is no crash sign."""
    sp2.sync_start().sync_pass()
    sp2.wait(200).sp2_status("CLOSED").wait(2500)
    m = sp2.mark()
    sp2.sync_pass()
    assert sp2.logs("rolling code", m) == []


def test_unrequested_status_between_sync_passes_keeps_the_code(sp2: Door) -> None:
    sp2.sync_start().sync_pass()
    sp2.wait(1500).sp2_status("CLOSED")
    m = sp2.mark()
    sp2.sync_pass()
    sp2.wait(1500)
    assert sp2.transmits(m)[0] == "GET_OPENINGS nibble=0 byte1=0 byte2=0 code=7"
    assert sp2.logs("rolling code", m) == []


def test_status_before_the_first_sync_query_does_not_settle_it(sp2: Door) -> None:
    """A STATUS the opener sends on its own before any query goes out says nothing of our code:
    queries left unanswered after it still move the code on."""
    sp2.sync_start().sp2_status("CLOSED")
    m = sp2.mark()
    sp2.sync_pass()
    sp2.wait(1500)
    sp2.sync_pass()
    assert sp2.log_texts("rolling code", m) == ["W Sync unanswered, rolling code +60"]


def _later_sync(sp2: Door) -> int:
    """A first sync that jumped, answered, then a sync() later in the same boot; its mark."""
    sp2.sync_start().sync_pass()
    sp2.wait(1500).sync_pass()  # unanswered: the first sync jumps
    sp2.wait(1500)
    answer_sync(sp2)
    assert not sp2.sync_pass()
    sp2.wait(500).openings(0)  # after the battery query
    m = sp2.mark()
    sp2.sync_start().sync_pass()
    sp2.wait(1500)
    return m


def test_later_sync_answered_keeps_the_code(sp2: Door) -> None:
    m = _later_sync(sp2)
    sp2.openings(12)
    sp2.sync_pass()
    sp2.wait(500)
    assert sp2.log_texts("rolling code", m) == []


def test_later_sync_unanswered_moves_the_code_on(sp2: Door) -> None:
    m = _later_sync(sp2)
    sp2.sync_pass()
    sp2.wait(500)
    assert sp2.log_texts("rolling code", m) == ["W Sync unanswered, rolling code +60"]


def test_clear_all_paired_devices_sends_everything_spaced(sp2: Door) -> None:
    """The four clears, then a status and the five paired device counts, 150 ms apart."""
    m = sp2.mark()
    sp2.clear_paired(0).wait(2000)
    assert sp2.timed_transmits(m) == [
        *(
            f"{1000 + 150 * i} CLEAR_PAIRED_DEVICES nibble={i} byte1=0 byte2=0 code={i}"
            for i in range(4)
        ),
        f"1600 {STATUS_QUERY_PACKET} code=4",
        *(
            f"{1750 + 150 * kind} {paired_query(kind)} code={kind + 5}"
            for kind in range(5)
        ),
    ]


@pytest.mark.parametrize("kind", range(1, 5))
def test_clear_one_kind_of_paired_devices(sp2: Door, kind: int) -> None:
    m = sp2.mark()
    sp2.clear_paired(kind).wait(1000)
    assert sp2.transmits(m, codes=False) == [
        f"CLEAR_PAIRED_DEVICES nibble={kind - 1} byte1=0 byte2=0",
        STATUS_QUERY_PACKET,
        paired_query(kind),
    ]


def test_clear_of_an_unknown_kind_sends_nothing(sp2: Door) -> None:
    m = sp2.mark()
    sp2.clear_paired(0xFF).wait(1000)
    assert sp2.transmits(m) == []


@pytest.mark.parametrize(("on", "second"), [(True, 1), (False, 0)], ids=["on", "off"])
def test_learn_sends_its_pair_then_status(sp2: Door, on: bool, second: int) -> None:
    m = sp2.mark()
    sp2.learn(on).wait(1000)
    assert sp2.timed_transmits(m) == [
        "1000 LEARN nibble=0 byte1=0 byte2=0 code=0",
        f"1150 LEARN nibble={second} byte1=0 byte2=0 code=1",
        f"1300 {STATUS_QUERY_PACKET} code=2",
    ]


def test_close_at_closed_cancels_a_queued_open(sp2: Door) -> None:
    """A Close at CLOSED sends nothing but calls off an Open waiting on a busy line."""
    sp2.sp2_status("CLOSED").line_busy()
    m = sp2.mark()
    sp2.open().close()
    sp2.free_line(1000)
    assert sp2.transmits(m) == []


def test_repeated_close_by_toggle_moves_the_door_once(sp2: Door) -> None:
    """Two Closes sent as TOGGLEs on a busy line are one Close."""
    sp2.sp2_status("OPEN").line_busy()
    m = sp2.mark()
    sp2.close().close()
    sp2.free_line(1000)
    assert sp2.transmits(m, codes=False) == [
        press_packet(TOGGLE),
        release_packet(TOGGLE),
    ]


def test_close_replacing_a_queued_move_to_position_calls_off_its_stop(
    sp2: Door,
) -> None:
    """The Close goes out in place of the move, and the move's timer must not stop it halfway."""
    sp2.sp2_status("CLOSED").durations(20, 20).line_busy()
    sp2.position(0.5)
    m = sp2.mark()
    sp2.sp2_status("OPENING").sp2_status("STOPPED").close().free_line(300)
    sp2.sp2_status("CLOSING").wait(15000)
    assert [
        t for t in sp2.transmits(m, codes=False) if t.startswith("DOOR_ACTION")
    ] == [
        press_packet(TOGGLE),
        release_packet(TOGGLE),
    ]


def test_clear_all_with_a_door_command_queued_drops_nothing(sp2: Door) -> None:
    """A clear of all paired devices fits an otherwise idle queue: the door has its own slot."""
    sp2.sp2_status("CLOSED").line_busy()
    m = sp2.mark()
    sp2.open().clear_paired(0)
    assert sp2.logs("Queue full", m) == []
    sp2.free_line(sp2.queue_size * 150 + 1000)
    assert sp2.transmits(m, codes=False) == [
        press_packet(OPEN),
        release_packet(OPEN),
        *(f"CLEAR_PAIRED_DEVICES nibble={i} byte1=0 byte2=0" for i in range(4)),
        STATUS_QUERY_PACKET,
        *(paired_query(kind) for kind in range(5)),
    ]


def test_delayed_position_close_replacing_a_queued_open_keeps_its_stop(
    sp2_delay: Door,
) -> None:
    """A delayed position CLOSE replacing a queued Open keeps its stop timer."""
    sp2_delay.sp2_status("OPEN").durations(18, 18).closing_delay(5).line_busy()
    sp2_delay.open()
    m = sp2_delay.mark()
    sp2_delay.position(0.5).wait(5000).line_busy(False).transmit()
    sp2_delay.wait(200).sp2_status("CLOSING").wait(12000)
    assert pressed(sp2_delay, m) == [
        press_packet(CLOSE),
        press_packet(STOP),
    ]


def test_queueing_sends_nothing_until_a_loop_pass(sp2: Door) -> None:
    """Only loop() sends: a command never goes out from the caller that queued it."""
    m = sp2.mark()
    sp2.light(True).lock(True).query_status()
    assert sp2.transmits(m) == []
    sp2.transmit()
    assert sp2.transmits(m, codes=False) == ["LIGHT nibble=1 byte1=0 byte2=0"]


def test_a_loop_pass_sends_one_packet_at_most(sp2: Door) -> None:
    m = sp2.mark()
    sp2.light(True).lock(True).query_status()
    for _ in range(5):
        sp2.transmit()
    assert len(sp2.transmits(m)) == 1


@pytest.mark.parametrize("idle_ms", [70_000, 2**31 + 5000], ids=["70s", "over_2^31ms"])
def test_open_after_a_long_idle_goes_out(sp2: Door, idle_ms: int) -> None:
    """An unanswered Open long ago is neither a repeat nor in flight, and the gap has passed."""
    sp2.sp2_status("CLOSED")
    sp2.open().wait(5000)  # past the status read of a press with no report
    m = sp2.mark()
    sp2.wait(idle_ms).open().wait(1000)
    assert sp2.transmits(m, codes=False) == [
        press_packet(OPEN),
        release_packet(OPEN),
    ]


@pytest.mark.parametrize("idle_ms", [70_000, 2**31 + 5000], ids=["70s", "over_2^31ms"])
def test_light_after_a_long_idle_goes_out(sp2: Door, idle_ms: int) -> None:
    sp2.light(True).wait(idle_ms)
    m = sp2.mark()
    sp2.light(False).wait(300)
    assert sp2.transmits(m, codes=False) == ["LIGHT nibble=0 byte1=0 byte2=0"]


def test_ignored_open_can_be_retried_after_its_answer_window(sp2: Door) -> None:
    """An Open the opener ignores stops counting as in flight, so a retry goes out."""
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(2600).sp2_status("CLOSED").open().wait(1000)
    assert [t for t in sp2.transmits(m, codes=False) if "byte1=1" in t] == [
        press_packet(OPEN),
        press_packet(OPEN),
    ]


def test_buffered_status_after_the_stop_press_keeps_the_close(sp2: Door) -> None:
    """A CLOSED sent before the STOP reached the opener does not use up the Close behind it."""
    sp2.obstruction_sensor().sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(200).close().wait(400)
    assert sp2.actions(m) == ["OPEN", "STOP"]
    sp2.sp2_status("CLOSED").wait(300).sp2_status("OPENING").wait(300).sp2_status(
        "STOPPED"
    )
    sp2.wait(1000)
    assert sp2.actions(m) == ["OPEN", "STOP", "CLOSE"]


def test_report_deferred_behind_an_unanswered_press_runs_once_it_lapses(
    sp2: Door,
) -> None:
    """An unanswered STOP's deferred CLOSED runs before the pending action expires."""
    sp2.obstruction_sensor().sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(200).close().wait(400).sp2_status("CLOSED").wait(2500)
    assert sp2.logs("did not answer", m) == []
    sp2.open().wait(400)
    assert sp2.actions(m) == ["OPEN", "STOP", "OPEN"]
    assert len([t for t in sp2.transmits(m, codes=False) if "byte1=1" in t]) == 3


def test_sync_on_a_busy_line_jumps_only_after_its_queries_go_unanswered(
    sp2: Door,
) -> None:
    """Queries still queued on a busy line are not unanswered: the code moves on only once they
    went out and their answer is overdue."""
    sp2.line_busy()
    m = sp2.mark()
    sp2.sync_start().sync_pass()
    sp2.wait(1500).sync_pass()
    sp2.wait(1500).sync_pass()
    assert sp2.logs("rolling code", m) == []
    sp2.free_line(500).sync_pass()
    assert sp2.logs("rolling code", m) == []
    sp2.wait(1500).sync_pass()
    sp2.wait(1500).sync_pass()
    assert sp2.log_texts("rolling code", m) == ["W Sync unanswered, rolling code +60"]


def test_delayed_close_calls_off_a_queued_open_at_once(sp2_delay: Door) -> None:
    """The last command wins: an Open waiting on a busy line never goes out after a Close."""
    sp2_delay.obstruction_sensor().closing_delay(5).sp2_status("CLOSED").line_busy()
    m = sp2_delay.mark()
    sp2_delay.open().close().free_line(1000)
    assert not any("nibble=1 byte1=1" in t for t in sp2_delay.transmits(m))


def test_stopped_after_the_encoder_moved_still_closes(sp2_enc: Door) -> None:
    """A door the encoder saw leave the closed limit is not taken for CLOSED: the Close follows."""
    d = sp2_enc.calibrated(at=0).obstruction_sensor()
    d.sp2_status("CLOSED")
    m = d.mark()
    d.open().wait(200).steps(3, +1, 100).close().wait(400).sp2_status("STOPPED").wait(
        1000
    )
    assert pressed(d, m) == [
        press_packet(OPEN),
        press_packet(STOP),
        press_packet(CLOSE),
    ]


def test_move_back_to_where_the_door_is_calls_off_the_queued_move(sp2: Door) -> None:
    """50% to 70% and back to 50% on a busy line: the queued OPEN and its stop timer go."""
    sp2.durations(20, 20).sp2_status("STOPPED").line_busy()
    assert sp2.door_position == 0.5
    m = sp2.mark()
    sp2.position(0.7).position(0.5).free_line(10000)
    assert sp2.transmits(m) == []


def test_close_replacing_a_queued_position_move_tracks_the_closing(sp2: Door) -> None:
    """The replaced move's delta goes with it: the position falls while the door closes."""
    sp2.durations(20, 20).sp2_status("STOPPED").line_busy()
    sp2.position(0.7).close().free_line(300)
    sp2.sp2_status("CLOSING").wait(4000)
    assert sp2.door_position < 0.5


@pytest.mark.parametrize("state", ["CLOSED", "CLOSING"])
def test_toggle_for_a_close_is_dropped_once_the_door_closes_without_it(
    sp2: Door, state: str
) -> None:
    """A Close's TOGGLE would stop a door already closing from the wall while it waited."""
    sp2.sp2_status("OPEN").line_busy()
    m = sp2.mark()
    sp2.close()
    sp2.sp2_status(state).free_line(1000)
    assert sp2.transmits(m) == []
    assert sp2.log_texts("not sending the Close", m) == [
        "D Door closed or closing, not sending the Close"
    ]


_STOPPED = ("sp2_status", ("STOPPED",))


@pytest.mark.parametrize(
    "schedule",
    [
        # The Disco, round 4: the STOP goes out about 300 ms after the OPEN, MOTOR_ON 12 ms before
        # it, STOPPED 1.51 s after the OPEN
        pytest.param(
            [(80, "close", ()), (288, "sp2_motor_on", ()), (1510, *_STOPPED)],
            id="motor_on_before_our_stop",
        ),
        pytest.param(
            [(80, "close", ()), (320, "sp2_motor_on", ()), (1510, *_STOPPED)],
            id="motor_on_after_our_stop",
        ),
        # The Disco, round 2: MOTOR_ON after the STOP, before its answer
        pytest.param(
            [(80, "close", ()), (450, "sp2_motor_on", ()), (1530, *_STOPPED)],
            id="motor_on_before_the_answer",
        ),
        pytest.param(
            [(700, "sp2_motor_on", ()), (700, "close", ()), (1100, *_STOPPED)],
            id="close_after_the_motor_on",
        ),
        # The STOP's STOPPED can take 2.2 s
        pytest.param(
            [(700, "sp2_motor_on", ()), (700, "close", ()), (2900, *_STOPPED)],
            id="stopped_2_2_s_after_the_stop",
        ),
        # An opener that never sends MOTOR_ON
        pytest.param([(80, "close", ()), (1530, *_STOPPED)], id="no_motor_on"),
    ],
)
def test_open_stopped_at_the_bottom_with_no_opening_stays_closed(
    sp2: Door, schedule: list[tuple[int, str, tuple[str, ...]]]
) -> None:
    """An Open from CLOSED, a Close that goes out as a STOP, then STOPPED with no OPENING ever
    reported (times from the Open). A MOTOR_ON comes about 0.3 s after a press, before any
    travel, so it shows nothing: the door never left CLOSED, the STOPPED is shown CLOSED, and
    neither the Close behind the STOP nor a later one sends a CLOSE, which would open it."""
    sp2.obstruction_sensor().sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open()
    now = 0
    for at, event, args in schedule:
        getattr(sp2.wait(at - now), event)(*args)
        now = at
    sp2.wait(2000).close().wait(1000)
    assert pressed(sp2, m) == [press_packet(OPEN), press_packet(STOP)], sp2.trace(m)
    assert sp2.state == "CLOSED"


@pytest.mark.parametrize(
    "motor_on_ms", [288, 320], ids=["before_our_stop", "after_our_stop"]
)
def test_stopped_shown_closed_turns_the_motor_sensor_off(
    sp2: Door, motor_on_ms: int
) -> None:
    """The Disco: MOTOR_ON around our STOP, then STOPPED at the bottom shown as CLOSED, which
    changes no state shown. The motor sensor still goes off, as it does for any report at rest,
    and a Stop then sends nothing to the resting door."""
    sp2.obstruction_sensor().sp2_status("CLOSED")
    sp2.open().wait(80).close().wait(motor_on_ms - 80).sp2_motor_on()
    sp2.wait(1510 - motor_on_ms).sp2_status("STOPPED").wait(2000)
    assert sp2.state == "CLOSED"
    assert not sp2.motor_on
    m = sp2.mark()
    sp2.stop().wait(500)
    assert pressed(sp2, m) == [], sp2.trace(m)


def test_open_reported_after_closed_shows_the_door_left(sp2: Door) -> None:
    """An OPEN with its OPENING and MOTOR_ON missed shows the door left CLOSED: a STOPPED after
    it is shown as it is, and a Close goes out."""
    sp2.obstruction_sensor().sp2_status("CLOSED").wait(1000)
    sp2.sp2_status("OPEN").wait(1000)
    m = sp2.mark()
    sp2.sp2_status("STOPPED").wait(500)
    assert sp2.state == "STOPPED", sp2.trace(m)
    sp2.close().wait(1000)
    assert press_packet(CLOSE) in sp2.transmits(m, codes=False), sp2.trace(m)


def test_boot_at_a_saved_0_answered_stopped_holds_the_close(sp2: Door) -> None:
    """The Far Garage after an OTA: the opener still answers STOPPED at the bottom, and the
    cover saved 0. The door is shown CLOSED; an Open then Close 80 ms sends no CLOSE, and nor
    does a later Close."""
    sp2.obstruction_sensor().restored_position(0.0).sp2_status("STOPPED").wait(1000)
    assert sp2.state == "CLOSED"
    m = sp2.mark()
    sp2.open().wait(80).close().wait(1440).sp2_status("STOPPED").wait(3000)
    assert pressed(sp2, m) == [press_packet(OPEN), press_packet(STOP)], sp2.trace(m)
    assert sp2.state == "CLOSED"
    m = sp2.mark()
    sp2.close().wait(1000)
    assert pressed(sp2, m) == [], sp2.trace(m)


def test_boot_at_a_saved_part_way_shows_stopped_and_closes(sp2: Door) -> None:
    sp2.obstruction_sensor().restored_position(0.5).sp2_status("STOPPED").wait(1000)
    assert sp2.state == "STOPPED"
    m = sp2.mark()
    sp2.close().wait(1000)
    assert pressed(sp2, m) == [press_packet(CLOSE)], sp2.trace(m)


def test_boot_at_a_saved_0_reported_opening_shows_its_stopped(sp2: Door) -> None:
    """The first report after boot shows the door moving: the boot rule is spent."""
    sp2.obstruction_sensor().restored_position(0.0).sp2_status("OPENING").wait(1000)
    sp2.sp2_status("STOPPED").wait(1000)
    assert sp2.state == "STOPPED"


def test_boot_at_a_saved_0_reported_closed_closes_as_before(sp2: Door) -> None:
    """A Close at a CLOSED the opener reports itself still sends its CLOSE."""
    sp2.obstruction_sensor().restored_position(0.0).sp2_status("CLOSED").wait(1000)
    assert sp2.state == "CLOSED"
    m = sp2.mark()
    sp2.close().wait(1000)
    assert pressed(sp2, m) == [press_packet(CLOSE)], sp2.trace(m)


def _stopped_taken_for_closed(sp2: Door) -> int:
    """The bench order: the opener's STOPPED at the closed limit is shown CLOSED; its mark."""
    sp2.obstruction_sensor().sp2_status("CLOSED")
    sp2.open().wait(80).close().wait(370).sp2_motor_on().wait(1080)
    m = sp2.mark()
    sp2.sp2_status("STOPPED")
    return m


def test_repeated_stopped_does_not_answer_an_open_from_a_stopped_shown_closed(
    sp2: Door,
) -> None:
    """The opener is at STOPPED, shown CLOSED: a STOPPED it repeats unprompted 200 ms after our
    Open shows nothing new and does not answer it. A quick Close then stops the Open."""
    _stopped_taken_for_closed(sp2)
    sp2.wait(5000)
    m = sp2.mark()
    sp2.open().wait(200).sp2_status("STOPPED").wait(100).close().wait(2000)
    assert pressed(sp2, m) == [press_packet(OPEN), press_packet(STOP)], sp2.trace(m)


def test_stopped_shown_as_closed_is_not_read_again(sp2: Door) -> None:
    """The opener answers STOPPED there until the next press: a read would only show STOPPED."""
    m = _stopped_taken_for_closed(sp2)
    sp2.wait(5000)
    assert status_queries(sp2, m) == 0, sp2.trace(m)
    assert sp2.state == "CLOSED"


def test_stopped_again_after_a_stopped_shown_closed_still_shows_closed(
    sp2: Door,
) -> None:
    """The opener answers STOPPED to every later query there: each one keeps showing CLOSED."""
    _stopped_taken_for_closed(sp2)
    sp2.wait(4000).sp2_status("STOPPED").wait(1000).sp2_status("STOPPED").wait(1000)
    assert sp2.state == "CLOSED"


def test_close_at_a_closed_the_opener_reports_after_a_stopped_shown_closed_goes_out(
    sp2: Door,
) -> None:
    """Only a STOPPED shown as CLOSED holds a Close back: once the opener reports CLOSED itself,
    a Close at CLOSED sends its CLOSE as before (#298 reads the status after it)."""
    sp2.obstruction_sensor().sp2_status("CLOSED")
    sp2.open().wait(80).close().wait(1450).sp2_status("STOPPED").wait(1000)
    sp2.sp2_status("CLOSED").wait(1000)
    m = sp2.mark()
    sp2.close().wait(400)
    assert pressed(sp2, m) == [press_packet(CLOSE)], sp2.trace(m)


def test_no_motor_on_move_reported_opening_then_stopped_closes(sp2: Door) -> None:
    """An opener that never sends MOTOR_ON: its OPENING report shows the door left the bottom, so
    the STOPPED is shown as it is and a later Close goes out."""
    sp2.obstruction_sensor().sp2_status("CLOSED")
    sp2.open().wait(300).sp2_status("OPENING").wait(2000)
    sp2.stop().wait(300).sp2_status("STOPPED").wait(1000)
    assert sp2.state == "STOPPED"
    m = sp2.mark()
    sp2.close().wait(400)
    assert pressed(sp2, m) == [press_packet(CLOSE)], sp2.trace(m)


@pytest.mark.parametrize(
    ("event", "args"),
    [("wait", (0,)), ("sp2_motor_on", ())],
    ids=["no_motor_on", "motor_on"],
)
def test_known_tradeoff_move_with_opening_lost_drops_the_close(
    sp2: Door, event: str, args: tuple[int, ...]
) -> None:
    """The trade-off: the motor ran for a second, but no OPENING came back (a MOTOR_ON or not),
    only STOPPED. The door is shown CLOSED and a Close sends nothing; Toggle or the wall button
    still move it."""
    sp2.obstruction_sensor().sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(700)
    getattr(sp2, event)(*args)
    sp2.wait(300).stop().wait(300).sp2_status("STOPPED").wait(1000)
    sp2.close().wait(400)
    assert pressed(sp2, m) == [press_packet(OPEN), press_packet(STOP)], sp2.trace(m)
    assert sp2.state == "CLOSED"


@pytest.mark.parametrize(
    ("start", "command", "moving", "end"),
    [("OPEN", "close", "CLOSING", "CLOSED"), ("CLOSED", "open", "OPENING", "OPEN")],
)
def test_move_ended_by_the_openers_report_adds_no_read(
    sp2: Door, start: str, command: str, moving: str, end: str
) -> None:
    sp2.obstruction_sensor().sp2_status(start)
    getattr(sp2, command)().wait(300).sp2_status(moving).wait(10000)
    m = sp2.mark()
    sp2.sp2_status(end).wait(6000)
    assert status_queries(sp2, m) == 0, sp2.trace(m)


@pytest.mark.parametrize("state", ["OPENING", "CLOSING"])
def test_door_seen_leaving_closed_shows_stopped_and_closes(
    sp2: Door, state: str
) -> None:
    """An OPENING or CLOSING report shows the door left CLOSED: the STOP's STOPPED is shown as it
    is, and the Close waiting behind it goes out."""
    sp2.obstruction_sensor().sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(50).sp2_status(state).wait(30).close().wait(1400).sp2_status(
        "STOPPED"
    ).wait(500)
    assert pressed(sp2, m) == [
        press_packet(OPEN),
        press_packet(STOP),
        press_packet(CLOSE),
    ], sp2.trace(m)
    assert sp2.state == "STOPPED"


@pytest.mark.parametrize(
    ("command", "action"), [("open", OPEN), ("toggle", TOGGLE)], ids=["open", "toggle"]
)
def test_open_and_toggle_go_out_from_a_stopped_shown_closed(
    sp2: Door, command: str, action: int
) -> None:
    """The door never left CLOSED and shows CLOSED: an Open or a Toggle still goes out."""
    sp2.obstruction_sensor().sp2_status("CLOSED")
    sp2.open().wait(80).close().wait(1400).sp2_status("STOPPED").wait(5000)
    assert sp2.state == "CLOSED"
    m = sp2.mark()
    getattr(sp2, command)().wait(400)
    assert pressed(sp2, m) == [press_packet(action)], sp2.trace(m)


def test_press_after_the_stop_drops_what_waits_when_the_wait_ends(sp2: Door) -> None:
    """Another door press goes out after the STOP while a Close waits behind it. When the wait
    for the STOP's answer ends, that press is still unanswered: the Close is dropped, not left
    waiting with no timer for a later report to send it."""
    sp2.obstruction_sensor().sp2_status("STOPPED")
    sp2.open().wait(80).close().wait(2200)
    sp2.sp2_command(DOOR_ACTION, OPEN, 1, 1).wait(3000)
    m = sp2.mark()
    sp2.sp2_status("STOPPED").wait(1000)
    assert "CLOSE" not in sp2.actions(m), sp2.trace(m)


def test_stopped_at_closed_with_no_motor_on_is_closed(sp2: Door) -> None:
    """The Stop beat the motor: the door never left CLOSED, and nothing follows."""
    sp2.obstruction_sensor().sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(700)
    sp2.close().wait(400).sp2_status("STOPPED").wait(1000)
    assert pressed(sp2, m) == [
        press_packet(OPEN),
        press_packet(STOP),
    ]
    assert sp2.state == "CLOSED"


def test_position_move_flushed_by_a_busy_line_calls_off_its_stop(sp2: Door) -> None:
    """A move to a position dropped after 10 s on a busy line never times its STOP, nor a later Open's."""
    sp2.durations(60, 60).sp2_status("STOPPED").line_busy()
    m = sp2.mark()
    sp2.position(0.7)
    assert not sp2.timer_pending("move_to_position")  # timed from the OPEN going out
    sp2.wait(10100).free_line(100)
    assert sp2.transmits(m) == []
    sp2.open().wait(200)
    assert sp2.actions(m) == ["OPEN", "OPEN"], sp2.trace(m)
    assert not sp2.timer_pending("move_to_position")


def test_position_move_held_by_a_busy_line_times_its_stop_from_the_open(
    sp2: Door,
) -> None:
    """The move's STOP comes 4 s after its OPEN goes out, not 4 s after the press."""
    sp2.durations(20, 20).sp2_status("STOPPED").line_busy()
    m = sp2.mark()
    sp2.position(0.7).wait(2000).free_line(3500)
    assert sp2.actions(m) == ["OPEN"], sp2.trace(m)
    sp2.wait(1000)
    assert sp2.actions(m) == ["OPEN", "STOP"], sp2.trace(m)


def _others(sp2: Door, m: int) -> list[str]:
    return [
        t for t in sp2.transmits(m, codes=False) if not t.startswith("TTC_SET_LIMIT")
    ]


@pytest.mark.parametrize(
    "short", [0, 1], ids=["fitting_goes_out_whole", "one_short_sends_none"]
)
@pytest.mark.parametrize(
    ("call", "args", "packets"),
    [
        pytest.param("clear_paired", (0,), 10, id="clear_all"),
        pytest.param("clear_paired", (1,), 3, id="clear_one"),
        pytest.param("learn", (True,), 3, id="learn_on"),
        pytest.param("learn", (False,), 3, id="learn_off"),
    ],
)
def test_sequence_goes_out_whole_or_not_at_all(
    sp2: Door, call: str, args: tuple[int | bool], packets: int, short: int
) -> None:
    """Half a clear or half a learn press would leave the opener half done."""
    sp2.line_busy()
    queue_ttc(sp2, range(sp2.queue_size - packets + short))
    m = sp2.mark()
    getattr(sp2, call)(*args)
    sp2.free_line(5000)
    assert len(_others(sp2, m)) == packets * (1 - short)
    assert len(sp2.logs("too full", m)) == short
    assert sp2.logs("Queue full", m) == []


@pytest.mark.parametrize("name", ["light", "lock"])
@pytest.mark.parametrize("wanted", [True, False])
def test_light_and_lock_commands_name_the_state_wanted(
    sp2: Door, name: str, wanted: bool
) -> None:
    """Also before the first STATUS, when the state is still unknown."""
    getattr(sp2, name)(wanted).free_line(300)
    assert sp2.transmits(codes=False) == [
        f"{name.upper()} nibble={int(wanted)} byte1=0 byte2=0"
    ]


def test_full_queue_drops_a_light_and_still_sends_the_door_command(sp2: Door) -> None:
    """Only the door command matters for safety, and it has its own slot."""
    sp2.sp2_status("OPENING").line_busy()
    queue_ttc(sp2, range(sp2.queue_size))
    m = sp2.mark()
    sp2.light(True).stop()
    assert sp2.log_texts("Queue full", m) == ["W Queue full, dropping LIGHT"]
    sp2.free_line(500)
    assert sp2.transmits(m, codes=False)[:2] == [
        press_packet(STOP),
        release_packet(STOP),
    ]
    sp2.free_line(5000)
    assert not any(t.startswith("LIGHT") for t in sp2.transmits(m, codes=False))


def test_press_answered_at_1_15_s_is_answered(sp2: Door) -> None:
    """A single press is answered in about 1.1 s: the OPENING then is its answer, and Stop stops."""
    sp2.obstruction_sensor().sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(1150).sp2_status("OPENING").wait(500).stop().wait(400)
    assert sp2.actions(m) == ["OPEN", "STOP"]
    assert sp2.state == "OPENING"


def test_closed_buffered_before_a_late_stopped_stays_closed(sp2: Door) -> None:
    """A CLOSED report after the MOTOR_ON sets the door at the bottom again, though it does not
    answer the STOP: the STOPPED that does is shown CLOSED, and the Close sends nothing."""
    sp2.obstruction_sensor().sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(700).sp2_motor_on().close().wait(1750)
    sp2.sp2_status("CLOSED").wait(450).sp2_status("STOPPED").wait(500)
    assert sp2.actions(m) == ["OPEN", "STOP"], sp2.trace(m)
    assert sp2.state == "CLOSED"


def test_unknown_state_when_the_answer_window_ends_drops_the_pending_close(
    sp2: Door,
) -> None:
    sp2.obstruction_sensor().sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(200).close().wait(400).sp2_status("CLOSED").received(
        "UNKNOWN"
    ).wait(3000)
    assert len(sp2.logs("dropping the pending command", m)) == 1
    assert sp2.actions(m) == ["OPEN", "STOP"]


def test_second_position_move_sends_its_open_again(sp2: Door) -> None:
    """Two moves up within a second: an OPEN twice does nothing more, and recovers a missed one."""
    sp2.durations(20, 20).sp2_status("STOPPED")
    m = sp2.mark()
    sp2.position(0.7).wait(400).position(0.8).wait(400)
    assert pressed(sp2, m) == [press_packet(OPEN)] * 2


def stopped_halfway(door: Door) -> Door:
    """At 50 %, 20 s from end to end."""
    door.durations(20, 20).sp2_status("CLOSED").position(0.5).wait(300)
    door.sp2_status("OPENING").wait(10000).sp2_status("STOPPED").wait(1000)
    return door


@pytest.mark.parametrize("down", [0.0, 0.2], ids=["same", "lower"])
def test_position_move_against_an_unanswered_press_stops_first(
    sp2: Door, down: float
) -> None:
    """After an Open from part way, a move to the same position or a lower one before OPENING is
    reported stops the door first."""
    stopped_halfway(sp2).open().wait(300)
    m = sp2.mark()
    sp2.position(sp2.door_position - down).wait(300)
    assert sp2.actions(m) == ["STOP"], sp2.trace(m)


BOTH_WAYS = pytest.mark.parametrize(
    ("position", "asked", "own_way", "other_way"),
    [(0.8, "OPEN", "OPENING", "CLOSING"), (0.2, "CLOSE", "CLOSING", "OPENING")],
    ids=["up", "down"],
)


@BOTH_WAYS
def test_ignored_position_move_does_not_stop_a_door_someone_moves_the_other_way(
    sp2: Door, position: float, asked: str, own_way: str, other_way: str
) -> None:
    """The opener ignores the press, and the wall button or a remote then moves the door."""
    m = stopped_halfway(sp2).mark()
    sp2.position(position).wait(2000).sp2_status(other_way).wait(8000)
    assert sp2.actions(m) == [asked], sp2.trace(m)


@BOTH_WAYS
def test_position_move_turned_around_is_not_stopped(
    sp2: Door, position: float, asked: str, own_way: str, other_way: str
) -> None:
    """The opener turns a closing door that meets something, or someone turns the door."""
    m = stopped_halfway(sp2).mark()
    sp2.position(position).wait(300).sp2_status(own_way).wait(2000)
    sp2.sp2_status(other_way).wait(8000)
    assert sp2.actions(m) == [asked], sp2.trace(m)


@BOTH_WAYS
def test_position_move_reported_late_is_stopped(
    sp2: Door, position: float, asked: str, own_way: str, other_way: str
) -> None:
    """A move the way ratgdo asked for is taken as its own, however late it is reported."""
    m = stopped_halfway(sp2).mark()
    sp2.position(position).wait(2000).sp2_status(own_way).wait(8000)
    assert sp2.actions(m) == [asked, "STOP"], sp2.trace(m)


def test_position_move_up_stops_a_door_that_ignores_it_and_keeps_closing(
    sp2: Door,
) -> None:
    """The opener takes neither OPEN and repeats its CLOSING: the door was not turned by anyone, and
    the move's STOP still halts it on its way down."""
    sp2.durations(20, 20).sp2_status("OPEN").close().wait(300).sp2_status("CLOSING")
    m = sp2.wait(8000).mark()
    sp2.open().wait(300).position(0.8).wait(1000).sp2_status("CLOSING").wait(6000)
    assert sp2.actions(m) == ["OPEN", "OPEN", "STOP"], sp2.trace(m)


def test_ignored_position_move_does_not_stop_a_door_the_encoder_shows_going_down(
    sp2_enc: Door,
) -> None:
    """The opener ignores the OPEN and does not report the move down someone starts."""
    sp2_enc.durations(20, 20).calibrated(at=50).sp2_status("STOPPED")
    m = sp2_enc.mark()
    sp2_enc.position(0.8).wait(2000).steps(30, -1, 200)
    assert sp2_enc.actions(m) == ["OPEN"], sp2_enc.trace(m)


def test_replacement_position_move_calls_off_the_old_ones_stop(sp2_delay: Door) -> None:
    """A move whose OPEN got no answer is replaced by a move down held back by the closing delay:
    the first move's STOP must not go out in its place, and the CLOSE gets its own STOP."""
    stopped_halfway(sp2_delay).position(0.7).wait(2600)
    m = sp2_delay.mark()
    sp2_delay.closing_delay(5).position(0.3).wait(5300)
    sp2_delay.sp2_status("CLOSING").wait(5000)
    assert sp2_delay.actions(m) == ["CLOSE", "STOP"], sp2_delay.trace(m)


def test_stop_while_the_motor_runs_goes_out_with_the_opening_report_lost(
    sp2: Door,
) -> None:
    """MOTOR_ON after an Open, then no OPENING past the press window: the Stop still goes."""
    sp2.sp2_status("CLOSED").open().wait(600).sp2_motor_on().wait(3000)
    m = sp2.mark()
    sp2.stop().wait(300)
    assert sp2.actions(m) == ["STOP"], sp2.trace(m)


@pytest.mark.parametrize(
    ("gap_ms", "sent"),
    [(300, ["OPEN"]), (2000, ["OPEN"]), (2700, ["OPEN", "OPEN"])],
    ids=["within_the_window", "late_in_the_window", "after_the_window"],
)
def test_open_repeated_at_closed_merges_until_the_answer_window_ends(
    sp2: Door, gap_ms: int, sent: list[str]
) -> None:
    """The opener starts its motor up to 600 ms after an OPEN and reports nothing before then: a
    repeat while the OPEN is unanswered is merged into it. After the 2.5 s window, with the door
    still reported CLOSED, the repeat goes out again: a missed OPEN is recovered."""
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(gap_ms).open().wait(400)
    assert sp2.actions(m) == sent, sp2.trace(m)


def test_closing_from_closed_by_the_wall_reads_the_status_again(sp2: Door) -> None:
    """A Close from the wall at CLOSED arms no read of ours: the CLOSING report arms one, so an
    opener that reports nothing more is read again 2 s after a full close."""
    sp2.durations(10, 10).sp2_status("CLOSED").wait(1000)
    m = sp2.mark()
    sp2.sp2_status("CLOSING").wait(12500)
    assert sp2.transmits(m, codes=False) == [STATUS_QUERY_PACKET]


@pytest.mark.parametrize(
    "reports",
    [[(8000, "CLOSED")], [(300, "STOPPED"), (300, "CLOSED")]],
    ids=["went_out", "called_off"],
)
def test_closing_from_closed_after_our_read_ended_reads_again(
    sp2: Door, reports: list[tuple[int, str]]
) -> None:
    """The read a Close at CLOSED armed went out, or a STOPPED called it off: a later Close from
    the wall arms its own."""
    sp2.obstruction_sensor().durations(10, 10).sp2_status("CLOSED").close()
    for wait_ms, state in reports:
        sp2.wait(wait_ms).sp2_status(state)
    sp2.wait(1000)
    m = sp2.mark()
    sp2.sp2_status("CLOSING").wait(12500)
    assert sp2.transmits(m, codes=False) == [STATUS_QUERY_PACKET]


def test_open_repeated_within_a_second_unanswered_goes_out_again(sp2: Door) -> None:
    """The opener never answers an OPEN at OPEN: the second one is sent like the first."""
    sp2.sp2_status("OPEN")
    m = sp2.mark()
    sp2.open().wait(300).open().wait(400)
    assert sp2.actions(m) == ["OPEN", "OPEN"], sp2.trace(m)


def test_stop_right_after_a_toggle_from_stopped_stops(sp2: Door) -> None:
    """The toggle's direction is unknown until the opener reports, but it moves the door."""
    sp2.sp2_status("STOPPED")
    m = sp2.mark()
    sp2.toggle().wait(300).stop().wait(300)
    assert sp2.actions(m) == ["TOGGLE", "STOP"]


def test_close_right_after_an_open_sent_while_closing_stops_first(sp2: Door) -> None:
    """The Open's direction goes ahead of the CLOSING from before it: the Close stops the door."""
    sp2.obstruction_sensor().sp2_status("CLOSING")
    m = sp2.mark()
    sp2.open().wait(300).close().wait(300)
    assert sp2.actions(m) == ["OPEN", "STOP"]


def test_door_command_dropped_while_a_position_move_runs_keeps_its_stop(
    sp2: Door,
) -> None:
    """A queued door command dropped by a stuck line does not call off the move under way: it
    stops at 50%."""
    sp2.durations(40, 40).sp2_status("CLOSED")
    m = sp2.mark()
    sp2.position(0.5).wait(300).sp2_status("OPENING").line_busy()
    sp2.sp2_command(DOOR_ACTION, TOGGLE, 1, 1).wait(10500).free_line(12000)
    assert pressed(sp2, m) == [
        press_packet(OPEN),
        press_packet(STOP),
    ]


def test_stop_held_by_a_busy_line_keeps_the_close_behind_it(sp2: Door) -> None:
    """The wait for the STOP's answer runs from its send, not from the Close press."""
    sp2.obstruction_sensor().sp2_status("OPENING").line_busy()
    m = sp2.mark()
    sp2.close().wait(4000).free_line(1000).sp2_status("STOPPED").wait(500)
    assert sp2.actions(m) == ["STOP", "CLOSE"], sp2.trace(m)
    assert sp2.logs("did not answer the STOP", m) == []


def test_stop_held_by_a_busy_line_and_never_answered_gives_up(sp2: Door) -> None:
    """Once the held STOP goes out the wait for its answer starts, and ends: nothing is stuck."""
    sp2.obstruction_sensor().sp2_status("OPENING").line_busy()
    m = sp2.mark()
    sp2.close().wait(4000).free_line(3600)
    assert len(sp2.logs("did not answer the STOP", m)) == 1


def test_status_buffered_when_the_line_frees_is_read_before_the_toggle(
    sp2: Door,
) -> None:
    """Without sensors a Close is a TOGGLE: a CLOSED waiting unread must stop it reopening."""
    sp2.sp2_status("OPEN").line_busy()
    m = sp2.mark()
    sp2.close().sp2_status_buffered("CLOSED").free_line(1000)
    assert [t for t in sp2.transmits(m) if t.startswith("DOOR_ACTION")] == []
    assert sp2.state == "CLOSED"


def test_close_after_an_unanswered_toggle_from_stopped_stops_first(sp2: Door) -> None:
    """The Toggle may have started the door opening; a CLOSE alone would be ignored then."""
    sp2.obstruction_sensor().sp2_status("STOPPED")
    m = sp2.mark()
    sp2.toggle().wait(300).close().wait(300)
    assert sp2.actions(m) == ["TOGGLE", "STOP"], sp2.trace(m)
    sp2.sp2_status("OPENING").wait(200).sp2_status("STOPPED").wait(500)
    assert sp2.actions(m) == ["TOGGLE", "STOP", "CLOSE"], sp2.trace(m)


def test_open_retried_after_a_stop_at_the_wall_goes_out(sp2: Door) -> None:
    """A STOPPED before the Open's OPENING ends the press: the retry is not taken as a repeat."""
    sp2.obstruction_sensor().sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(400).sp2_status("STOPPED").wait(100).open().wait(400)
    assert sp2.actions(m) == ["OPEN", "OPEN"], sp2.trace(m)


def test_stop_replaced_while_held_by_a_busy_line_still_ends_the_wait(sp2: Door) -> None:
    """A newer press takes the held STOP's place: the wait behind it must still end."""
    sp2.obstruction_sensor().sp2_status("OPENING").line_busy()
    sp2.close().wait(300).sp2_command(DOOR_ACTION, OPEN, 1, 1).wait(3200).free_line(
        4000
    )
    m = sp2.mark()
    sp2.stop().wait(500)
    assert sp2.actions(m) == ["STOP"], sp2.trace(m)


OPEN_PRESS = press_packet(OPEN)
OPEN_RELEASE = release_packet(OPEN)
STOP_PRESS = press_packet(STOP)
STOP_RELEASE = release_packet(STOP)
CLOSE_PRESS = press_packet(CLOSE)
CLOSE_RELEASE = release_packet(CLOSE)


Presses = tuple[tuple[str, tuple[str | bool, ...]], ...]


def press_all(sp2: Door, presses: Presses) -> None:
    for name, args in presses:
        getattr(sp2, name)(*args)


OPENING = ("sp2_status", ("OPENING",))
CLOSED = ("sp2_status", ("CLOSED",))


LIGHT_ON = "LIGHT nibble=1 byte1=0 byte2=0"
BUSY_WARNING = "W Line busy for 10s, GDO connected? Dropping queued commands"
SENSORS = ("obstruction_sensor", ())
BUSY_LINE_CASES = [
    pytest.param((CLOSED, ("open", ())), [OPEN_PRESS, OPEN_RELEASE], id="open"),
    pytest.param(
        (SENSORS, ("sp2_status", ("OPEN",)), ("close", ())),
        [CLOSE_PRESS, CLOSE_RELEASE],
        id="close",
    ),
    pytest.param((OPENING, ("stop", ())), [STOP_PRESS, STOP_RELEASE], id="stop"),
    pytest.param((("lock", (False,)),), ["LOCK nibble=0 byte1=0 byte2=0"], id="unlock"),
    pytest.param((("light", (True,)),), [LIGHT_ON, STATUS_QUERY_PACKET], id="light"),
    pytest.param((("query_status", ()),), [STATUS_QUERY_PACKET], id="query"),
    pytest.param(
        (CLOSED, ("open", ()), ("light", (True,))),
        [OPEN_PRESS, OPEN_RELEASE, LIGHT_ON, STATUS_QUERY_PACKET],
        id="open_and_light",
    ),
]


def test_command_held_by_reception_that_never_pauses_is_dropped_after_10s(
    sp2: Door,
) -> None:
    """Time spent waiting to read counts toward the stuck-line flush: the OPEN never goes out."""
    sp2.sp2_status("CLOSED").sp2_rx_flood("CLOSED")
    m = sp2.mark()
    sp2.open().wait(10500)
    sp2.sp2_rx_flood(None).wait(500)
    assert sp2.transmits(m) == []
    assert sp2.log_texts("Line busy", m) == [BUSY_WARNING]


@pytest.mark.parametrize(("presses", "sent"), BUSY_LINE_CASES)
def test_no_per_command_age_out_after_9_9_s_busy(
    sp2: Door, presses: Presses, sent: list[str]
) -> None:
    """A stuck line flushes the whole queue and nothing ages out alone: 9.9 s busy, all of it goes."""
    sp2.line_busy()
    m = sp2.mark()
    press_all(sp2, presses)
    sp2.wait(9900).free_line(1000)
    assert sp2.transmits(m, codes=False) == sent, sp2.trace(m)
    assert sp2.logs("Line busy", m) == []


def test_no_per_command_age_out_on_a_slow_line(sp2: Door) -> None:
    """A stuck line flushes the whole queue and nothing ages out alone: 29.9 s queued on a slow line."""
    sp2.line_busy()
    m = sp2.mark()
    sp2.light(True).lock(True).query_status()
    sp2.wait(9900).free_line(100).line_busy().wait(9900).free_line(100).line_busy()
    sp2.wait(9900).free_line(1000)
    assert sp2.transmits(m, codes=False) == [
        LIGHT_ON,
        "LOCK nibble=1 byte1=0 byte2=0",
        STATUS_QUERY_PACKET,
        STATUS_QUERY_PACKET,  # the light's
    ], sp2.trace(m)
    assert sp2.logs("Line busy", m) == []


@pytest.mark.parametrize(("presses", "sent"), BUSY_LINE_CASES)
def test_line_busy_10_s_drops_everything(
    sp2: Door, presses: Presses, sent: list[str]
) -> None:
    """A line busy 10 s means the opener is gone: everything queued is dropped, with one warning."""
    sp2.line_busy()
    m = sp2.mark()
    press_all(sp2, presses)
    sp2.wait(10100).free_line(1000)
    assert sp2.transmits(m, codes=False) == [], sent
    assert sp2.log_texts("Line busy", m) == [BUSY_WARNING]


def test_line_busy_10_s_drops_a_press_release_too(sp2: Door) -> None:
    """The release waiting behind a press that went out is part of what a stuck line drops."""
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().transmit().line_busy().wait(10300).free_line(1000)
    assert sp2.transmits(m, codes=False) == [OPEN_PRESS], sp2.trace(m)
    assert sp2.log_texts("Line busy", m) == [BUSY_WARNING]


def test_line_busy_before_a_release_drops_the_release_and_the_close_since(
    sp2: Door,
) -> None:
    """The 10 s clock runs whatever packet is blocked, a release too: a line gone for a minute
    after an Open sends neither its release nor the STOP of a Close pressed since, and the CLOSE
    that waited behind that STOP is not sent once the line is back. (An Open pressed again
    while the first is unanswered queues nothing.)"""
    sp2.obstruction_sensor().sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().transmit().line_busy().wait(300).close().wait(60000).free_line(1000)
    sp2.sp2_status("STOPPED").wait(4000)
    assert sp2.transmits(m, codes=False) == [OPEN_PRESS], sp2.trace(m)
    assert sp2.log_texts("Line busy", m) == [BUSY_WARNING]


def test_toggle_held_by_the_closing_delay_replaces_an_open_queued_on_a_busy_line(
    sp2_delay: Door,
) -> None:
    """The last press wins: the Open still queued when the line frees does not go out ahead of
    the Toggle the closing delay holds back."""
    sp2_delay.closing_delay(5).sp2_status("OPEN").line_busy()
    m = sp2_delay.mark()
    sp2_delay.open().wait(300).toggle().wait(1000).free_line(6000)
    assert sp2_delay.transmits(m, codes=False) == [
        press_packet(TOGGLE),
        release_packet(TOGGLE),
    ], sp2_delay.trace(m)


def test_line_busy_10_s_drops_the_stop_and_the_close_behind_it(sp2: Door) -> None:
    """Close while opening on a line gone for 10 s: neither its STOP nor its CLOSE goes out
    later, and the next Close works once the line is back."""
    sp2.obstruction_sensor().sp2_status("OPENING").line_busy()
    m = sp2.mark()
    sp2.close().wait(10100).free_line(100)
    sp2.sp2_status("OPEN").wait(4000)
    assert sp2.transmits(m, codes=False) == [], sp2.trace(m)
    sp2.close().wait(500)
    assert sp2.transmits(m, codes=False) == [CLOSE_PRESS, CLOSE_RELEASE], sp2.trace(m)


def test_line_busy_warning_comes_again_for_each_wait(sp2: Door) -> None:
    """The warning is not latched: each command that waits 10 s on a stuck line warns again, so
    logs read hours later still show it."""
    sp2.line_busy()
    m = sp2.mark()
    sp2.light(True).wait(10100).light(False).wait(10100)
    assert sp2.log_texts("Line busy", m) == [BUSY_WARNING] * 2


@pytest.mark.parametrize(
    ("presses", "sent"),
    [
        pytest.param(
            (("sp2_status", ("OPEN",)), ("open", ())), "OPEN", id="open_at_open"
        ),
        pytest.param(
            (SENSORS, ("sp2_status", ("CLOSED",)), ("close", ())),
            "CLOSE",
            id="close_at_closed",
        ),
    ],
)
def test_stop_after_a_press_that_moves_nothing_sends_no_stop(
    sp2: Door, presses: Presses, sent: str
) -> None:
    """An Open at OPEN or a Close at CLOSED, still unanswered, leaves the door at its end."""
    m = sp2.mark()
    press_all(sp2, presses)
    sp2.wait(300).stop().wait(1000)
    assert sp2.actions(m) == [sent], sp2.trace(m)
    assert len(sp2.logs("The door is not moving", m)) == 1


@pytest.mark.parametrize("kind", range(5))
def test_paired_device_reply_stores_its_count(sp2: Door, kind: int) -> None:
    sp2.paired(kind, 3)
    assert sp2.count(kind) == 3


def test_openings_reply_stores_its_count(sp2: Door) -> None:
    sp2.openings(0x1234)
    assert sp2.count(5) == 0x1234


def test_commands_on_a_busy_line_all_go_out_in_order(sp2: Door) -> None:
    """A light and a lock sent while the line is busy both go out, with consecutive codes."""
    sp2.line_busy()
    m = sp2.mark()
    sp2.light().lock()
    sp2.line_busy(False).transmit().wait(1000)
    assert sp2.transmits(m) == [
        "LIGHT nibble=1 byte1=0 byte2=0 code=0",
        "LOCK nibble=1 byte1=0 byte2=0 code=1",
        f"{STATUS_QUERY_PACKET} code=2",  # the light's
    ]


def test_commands_sent_together_go_out_150_ms_apart(sp2: Door) -> None:
    m = sp2.mark()
    sp2.light().lock().wait(1000)
    assert [f"{e.t} {e.text}" for e in sp2.since(m, "tx")] == [
        "1000 LIGHT nibble=1 byte1=0 byte2=0 code=0",
        "1150 LOCK nibble=1 byte1=0 byte2=0 code=1",
        f"1651 {STATUS_QUERY_PACKET} code=2",  # the light's
    ]


def test_open_while_a_lock_waits_goes_out(sp2: Door) -> None:
    """The door press goes out first, its release 150 ms later, then the light."""
    sp2.sp2_status("CLOSED").line_busy()
    m = sp2.mark()
    sp2.lock().open()
    sp2.line_busy(False).transmit().wait(1000)
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
        "LOCK nibble=1 byte1=0 byte2=0 code=1",
    ]


def test_stop_while_a_lock_waits_goes_out(sp2: Door) -> None:
    sp2.sp2_status("OPENING").line_busy()
    m = sp2.mark()
    sp2.lock().stop()
    sp2.line_busy(False).transmit().wait(1000)
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=3 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=3 byte1=0 byte2=1 code=0",
        "LOCK nibble=1 byte1=0 byte2=0 code=1",
    ]


def test_stop_right_after_an_open_stops_the_door_after_its_release(sp2: Door) -> None:
    """The door still reads CLOSED, but the Open went out: the Stop is a STOP."""
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(50).stop().wait(1000)
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
        "DOOR_ACTION nibble=3 byte1=1 byte2=1 code=1",
        "DOOR_ACTION nibble=3 byte1=0 byte2=1 code=1",
    ]
    assert sp2.logs("not moving", m) == []


def test_stop_before_the_opener_reports_opening_stops_the_door(sp2: Door) -> None:
    """Open from CLOSED, then Stop 1 s later while the opener has not reported the move yet."""
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(1000).stop().wait(1000)
    assert [f"{e.t} {e.text}" for e in sp2.since(m, "tx")] == [
        "1000 DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "1150 DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
        "2000 DOOR_ACTION nibble=3 byte1=1 byte2=1 code=1",
        "2150 DOOR_ACTION nibble=3 byte1=0 byte2=1 code=1",
    ]
    assert sp2.logs("not moving", m) == []


def test_status_obstruction_is_shown_before_the_pin_is_detected(sp2: Door) -> None:
    """Without a detected beam pin the STATUS packet's obstruction bit is all there is."""
    m = sp2.mark()
    sp2.sp2_status("OPEN", obstructed=True)
    assert sp2.obstructions(m) == ["OBSTRUCTED"], sp2.trace(m)


def test_status_obstruction_is_ignored_once_the_pin_is_detected(sp2: Door) -> None:
    """A STATUS packet only comes on a change or a query, so its obstruction bit can go stale; it
    is never counted alongside a detected beam pin."""
    sp2.pin(False)
    m = sp2.mark()
    sp2.sp2_status("OPEN", obstructed=True)
    assert sp2.obstructions(m) == [], sp2.trace(m)
    assert sp2.obstruction == "CLEAR"


def test_a_move_the_way_of_an_unanswered_open_sends_it_again(sp2: Door) -> None:
    """The opener may have missed the Open: no STOP first, only the one that ends the move."""
    sp2.durations(12, 12).sp2_status("CLOSED").open().wait(500)
    m = sp2.mark()
    sp2.position(0.5).wait(500).sp2_status("OPENING").wait(8000)
    assert pressed(sp2, m) == [press_packet(OPEN), press_packet(STOP)], sp2.trace(m)


def test_a_close_goes_out_once_the_opener_lost_track_of_a_closed_door(
    sp2: Door,
) -> None:
    """With a beam pin, a STOPPED shown as CLOSED holds the Close back; an UNKNOWN after it does not."""
    sp2.obstruction_sensor().sp2_status("CLOSED").sp2_status("STOPPED")
    assert sp2.state == "CLOSED", sp2.trace()
    sp2.sp2_status("UNKNOWN")
    m = sp2.mark()
    sp2.close().wait(500)
    assert pressed(sp2, m) == [press_packet(CLOSE)], sp2.trace(m)


def test_a_door_estimated_at_the_top_stays_there_as_it_goes_on(sp2: Door) -> None:
    """It ran for its whole opening time, stopped short of its limit and goes on."""
    sp2.durations(10, 0).sp2_status("CLOSED").sp2_status("OPENING").wait(12_000)
    sp2.sp2_status("STOPPED").sp2_status("OPENING").wait(500)
    assert sp2.door_position == 1.0, sp2.trace()
    assert not sp2.timer_pending("position_sync"), sp2.trace()


def test_clearing_an_unknown_kind_of_device_sends_nothing(sp2: Door) -> None:
    """A lambda can pass PairedDevice::UNKNOWN."""
    m = sp2.mark()
    sp2.clear_paired(0xFF).wait(2000)
    assert sp2.transmits(m) == []
