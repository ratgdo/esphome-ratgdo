"""Security+ 2.0 packets with the real Secplus2Door: a door command is a press packet, then a
release packet 150 ms after the press went out, and a STATUS packet carries the door, light, lock,
obstruction and learn states. Records main's behaviour; test_secplus.py covers DoorControl on top."""

from __future__ import annotations

from collections.abc import Callable

import pytest

from .door import Door


def test_status_packet_sets_every_state(sp2: Door) -> None:
    m = sp2.mark()
    sp2.sp2_status("CLOSED", light=True, lock=True, learn=True)
    assert sp2.states(m) == ["CLOSED"]
    assert [e.text for e in sp2.since(m, "received")] == [
        "light ON",
        "lock LOCKED",
        "obstruction CLEAR",
        "learn ACTIVE",
    ]


def test_status_packet_obstruction(sp2: Door) -> None:
    m = sp2.mark()
    sp2.sp2_status("OPEN", obstructed=True)
    assert "obstruction OBSTRUCTED" in [e.text for e in sp2.since(m, "received")]


def test_door_command_is_press_then_release(sp2: Door) -> None:
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(1000)
    assert sp2.timed_transmits(m) == [
        "1000 DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "1150 DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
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


def test_toggle_while_a_stop_waits_goes_out_after_it(sp2: Door) -> None:
    """A toggle sent while a STOP waits on a busy line queues behind it: it toggles from there."""
    sp2.sp2_status("OPENING").line_busy()
    m = sp2.mark()
    sp2.stop().toggle()
    sp2.free_line(1000)
    assert sp2.actions(m) == ["STOP", "TOGGLE"]
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=3 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=3 byte1=0 byte2=1 code=0",
        "DOOR_ACTION nibble=2 byte1=1 byte2=1 code=1",
        "DOOR_ACTION nibble=2 byte1=0 byte2=1 code=1",
    ]
    m = sp2.mark()
    sp2.sp2_status("STOPPED").open().wait(1000)
    assert [t.split(" ")[-1] for t in sp2.transmits(m)] == ["code=2", "code=2"]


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
        (Door.query_status, "GET_STATUS nibble=0 byte1=0 byte2=0"),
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
    sp2.wait(1000)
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
    assert [e.text for e in sp2.since(m, "received")] == [
        "light OFF",
        "lock UNLOCKED",
        "obstruction CLEAR",
        "learn INACTIVE",
    ]


# CommandType values (secplus2_door.h) for commands the Door helpers do not name
GET_OPENINGS = 0x48B
GET_PAIRED_DEVICES = 0x307
CLEAR_PAIRED_DEVICES = 0x30D
SET_TTC = 0x402
QUEUE_SIZE = 12  # Secplus2Door::COMMAND_QUEUE_SIZE


def queue_ttc(sp2: Door, seconds: range) -> None:
    """One SET_TTC per value: commands that are never merged, to fill the queue with."""
    for value in seconds:
        sp2.sp2_command(SET_TTC, 0, 0, value)


def test_commands_on_a_busy_line_all_go_out_in_order(sp2: Door) -> None:
    """Commands sent while a packet waits are queued, not dropped, and take consecutive codes.
    They go out one at a time, 150 ms apart."""
    sp2.line_busy()
    m = sp2.mark()
    sp2.light().lock().query_status().sp2_command(GET_OPENINGS)
    assert sp2.transmits(m) == []
    sp2.free_line(1000)
    assert sp2.timed_transmits(m) == [
        "1000 LIGHT nibble=1 byte1=0 byte2=0 code=0",
        "1150 LOCK nibble=1 byte1=0 byte2=0 code=1",
        "1300 GET_STATUS nibble=0 byte1=0 byte2=0 code=2",
        "1450 GET_OPENINGS nibble=0 byte1=0 byte2=0 code=3",
    ]


def test_door_press_goes_ahead_of_a_queued_light(sp2: Door) -> None:
    """A door command is not held up by the other kinds queued before it."""
    sp2.sp2_status("CLOSED").line_busy()
    m = sp2.mark()
    sp2.light().open().wait(500)
    sp2.free_line(1000)
    assert sp2.timed_transmits(m) == [
        "1500 DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "1650 DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
        "1800 LIGHT nibble=1 byte1=0 byte2=0 code=1",
    ]


def test_release_is_timed_from_a_press_that_waited(sp2: Door) -> None:
    """A press that waits for the gap after another packet has its release timed from when the
    press goes out."""
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    sp2.light().wait(10).open().wait(1000)
    assert sp2.timed_transmits(m) == [
        "1000 LIGHT nibble=1 byte1=0 byte2=0 code=0",
        "1150 DOOR_ACTION nibble=1 byte1=1 byte2=1 code=1",
        "1300 DOOR_ACTION nibble=1 byte1=0 byte2=1 code=1",
    ]


def test_two_commands_between_press_and_release_follow_the_release(sp2: Door) -> None:
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(20).light().wait(20).query_status().wait(1000)
    assert sp2.timed_transmits(m) == [
        "1000 DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "1150 DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
        "1300 LIGHT nibble=1 byte1=0 byte2=0 code=1",
        "1450 GET_STATUS nibble=0 byte1=0 byte2=0 code=2",
    ]


def test_release_on_a_busy_line_still_goes_out_first(sp2: Door) -> None:
    """A collision on the release keeps it at the head: the command queued behind it waits."""
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(50).line_busy().light().wait(300)
    assert sp2.transmits(m) == ["DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0"]
    sp2.free_line(1000)
    assert sp2.timed_transmits(m) == [
        "1000 DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "1350 DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
        "1500 LIGHT nibble=1 byte1=0 byte2=0 code=1",
    ]


def test_full_queue_logs_and_drops(sp2: Door) -> None:
    sp2.line_busy()
    m = sp2.mark()
    queue_ttc(sp2, range(QUEUE_SIZE + 1))
    assert [e.text for e in sp2.logs("queue full", m)] == [
        "W Dropping SET_TTC: queue full"
    ]
    sp2.free_line(QUEUE_SIZE * 150)
    assert sp2.transmits(m) == [
        f"SET_TTC nibble=0 byte1=0 byte2={seconds} code={seconds}"
        for seconds in range(QUEUE_SIZE)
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


def test_newer_light_and_lock_commands_replace_queued_ones(sp2: Door) -> None:
    sp2.line_busy()
    m = sp2.mark()
    sp2.light(True).lock(True).light(False).lock(False)
    sp2.free_line(1000)
    assert sp2.transmits(m) == [
        "LIGHT nibble=0 byte1=0 byte2=0 code=0",
        "LOCK nibble=0 byte1=0 byte2=0 code=1",
    ]
    assert [e.text for e in sp2.logs(": replaced", m)] == [
        "D Removing queued LIGHT: replaced",
        "D Removing queued LOCK: replaced",
    ]


@pytest.mark.parametrize("name", ["LIGHT", "LOCK"])
def test_two_queued_toggles_cancel(sp2: Door, name: str) -> None:
    """Two light or lock toggles change nothing: neither goes out."""
    send = getattr(sp2, name.lower())
    sp2.line_busy()
    m = sp2.mark()
    send("TOGGLE")
    send("TOGGLE")
    sp2.free_line(1000)
    assert sp2.transmits(m) == []


@pytest.mark.parametrize("name", ["LIGHT", "LOCK"])
def test_toggle_queues_behind_an_absolute_command(sp2: Door, name: str) -> None:
    """ON then TOGGLE ends OFF: the toggle does not replace the ON."""
    send = getattr(sp2, name.lower())
    sp2.line_busy()
    m = sp2.mark()
    send(True)
    send("TOGGLE")
    sp2.free_line(1000)
    assert sp2.transmits(m) == [
        f"{name} nibble=1 byte1=0 byte2=0 code=0",
        f"{name} nibble=2 byte1=0 byte2=0 code=1",
    ]


@pytest.mark.parametrize("name", ["LIGHT", "LOCK"])
def test_absolute_command_replaces_a_queued_toggle(sp2: Door, name: str) -> None:
    send = getattr(sp2, name.lower())
    sp2.line_busy()
    m = sp2.mark()
    send("TOGGLE")
    send(True)
    sp2.free_line(1000)
    assert sp2.transmits(m) == [f"{name} nibble=1 byte1=0 byte2=0 code=0"]


def test_two_queued_door_toggles_cancel(sp2: Door) -> None:
    sp2.sp2_status("STOPPED").line_busy()
    m = sp2.mark()
    sp2.toggle().toggle()
    assert sp2.actions(m) == ["TOGGLE", "TOGGLE"]
    sp2.free_line(1000)
    assert sp2.transmits(m) == []


def test_door_toggle_queues_behind_an_open(sp2: Door) -> None:
    sp2.sp2_status("STOPPED").line_busy()
    m = sp2.mark()
    sp2.open().toggle()
    sp2.free_line(1000)
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
        "DOOR_ACTION nibble=2 byte1=1 byte2=1 code=1",
        "DOOR_ACTION nibble=2 byte1=0 byte2=1 code=1",
    ]


def test_repeated_queries_are_coalesced(sp2: Door) -> None:
    """A query waiting at the tail is not queued twice; one behind another command reads what
    that command changed, so it is."""
    sp2.line_busy()
    m = sp2.mark()
    sp2.query_status().sp2_command(GET_OPENINGS).query_status()
    sp2.sp2_command(GET_OPENINGS).light().query_status()
    sp2.free_line(2000)
    assert sp2.transmits(m, codes=False) == [
        "GET_STATUS nibble=0 byte1=0 byte2=0",
        "GET_OPENINGS nibble=0 byte1=0 byte2=0",
        "LIGHT nibble=1 byte1=0 byte2=0",
        "GET_STATUS nibble=0 byte1=0 byte2=0",
    ]


def test_query_after_a_clear_is_kept(sp2: Door) -> None:
    """The refresh queued after CLEAR_PAIRED_DEVICES is not merged into the query before it."""
    sp2.line_busy()
    m = sp2.mark()
    sp2.sp2_command(GET_PAIRED_DEVICES, 1).sp2_command(CLEAR_PAIRED_DEVICES, 0)
    sp2.sp2_command(GET_PAIRED_DEVICES, 1)
    sp2.free_line(2000)
    assert sp2.transmits(m, codes=False) == [
        "GET_PAIRED_DEVICES nibble=1 byte1=0 byte2=0",
        "CLEAR_PAIRED_DEVICES nibble=0 byte1=0 byte2=0",
        "GET_PAIRED_DEVICES nibble=1 byte1=0 byte2=0",
    ]


def test_stop_gets_into_a_full_queue(sp2: Door) -> None:
    """A full queue drops its oldest other command for a door command: a Stop is never lost."""
    sp2.sp2_status("OPENING").line_busy()
    m = sp2.mark()
    queue_ttc(sp2, range(QUEUE_SIZE))
    sp2.stop()
    assert [e.text for e in sp2.logs("queue full", m)] == [
        "W Dropping SET_TTC: queue full"
    ]
    sp2.free_line((QUEUE_SIZE + 2) * 150)
    assert sp2.transmits(m, codes=False) == [
        "DOOR_ACTION nibble=3 byte1=1 byte2=1",
        "DOOR_ACTION nibble=3 byte1=0 byte2=1",
        *(
            f"SET_TTC nibble=0 byte1=0 byte2={seconds}"
            for seconds in range(1, QUEUE_SIZE)
        ),
    ]


def test_stop_at_rest_cancels_a_queued_open(sp2: Door) -> None:
    """Stop calls off an Open still waiting on a busy line, though the door has not moved yet."""
    sp2.sp2_status("CLOSED").line_busy()
    m = sp2.mark()
    sp2.light().open().stop()
    sp2.free_line(1000)
    assert sp2.transmits(m) == ["LIGHT nibble=1 byte1=0 byte2=0 code=0"]
    assert sp2.logs("not moving", m) == []


def test_stop_right_after_a_press_stops_the_door_after_its_release(sp2: Door) -> None:
    """The door still reads CLOSED, but the Open went out: the Stop is a STOP, not "not moving"."""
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


def test_release_keeps_the_press_code_when_the_counter_moves(sp2: Door) -> None:
    """A sync that bumps the rolling code while a release waits does not change the release."""
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(50).line_busy().advance_code(60).wait(300)
    sp2.line_busy(False).transmit().light().wait(1000)
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
        "LIGHT nibble=1 byte1=0 byte2=0 code=61",
    ]


@pytest.mark.parametrize(
    ("waited", "sent"),
    [
        (5100, ["GET_STATUS nibble=0 byte1=0 byte2=0"]),
        (
            4500,
            [
                "DOOR_ACTION nibble=1 byte1=1 byte2=1",
                "DOOR_ACTION nibble=1 byte1=0 byte2=1",
                "LIGHT nibble=1 byte1=0 byte2=0",
                "GET_STATUS nibble=0 byte1=0 byte2=0",
            ],
        ),
    ],
    ids=["over_5s_dropped", "under_5s_sent"],
)
def test_actions_waiting_too_long_are_dropped(
    sp2: Door, waited: int, sent: list[str]
) -> None:
    """A door, light or lock command that waited over 5 s on a busy line is not sent late;
    a query still is."""
    sp2.sp2_status("CLOSED").line_busy()
    m = sp2.mark()
    sp2.open().light().query_status().wait(waited)
    sp2.free_line(1000)
    assert sp2.transmits(m, codes=False) == sent
    dropped = [e.text for e in sp2.logs("too long", m)]
    assert dropped == (
        [
            "W Dropping DOOR_ACTION: waited too long",
            "W Dropping LIGHT: waited too long",
        ]
        if waited > 5000
        else []
    )


@pytest.mark.parametrize("name", ["LIGHT", "LOCK"])
def test_toggle_behind_a_dropped_command_goes_with_it(sp2: Door, name: str) -> None:
    """ON then TOGGLE means OFF: when the stale ON is dropped, its toggle is too, rather than
    turning the light on. The status is read back, as the state was set as if they went out."""
    send = getattr(sp2, name.lower())
    sp2.line_busy()
    m = sp2.mark()
    send(True)
    sp2.wait(4000)
    send("TOGGLE")
    sp2.wait(1100).free_line(1000)
    assert sp2.transmits(m, codes=False) == ["GET_STATUS nibble=0 byte1=0 byte2=0"]
    assert len(sp2.logs("too long", m)) == 2


def test_stop_at_rest_calls_off_a_queued_move_to_position(sp2: Door) -> None:
    """The move's timer goes with the Open it timed: no STOP goes out halfway, and a later Open
    is not held behind one."""
    sp2.sp2_status("CLOSED").durations(20, 20).line_busy()
    sp2.position(0.5)
    m = sp2.mark()
    sp2.stop().free_line(11000)
    assert sp2.transmits(m) == []
    m = sp2.mark()
    sp2.open().wait(1000)
    assert sp2.transmits(m, codes=False) == [
        "DOOR_ACTION nibble=1 byte1=1 byte2=1",
        "DOOR_ACTION nibble=1 byte1=0 byte2=1",
    ]


def test_dropped_move_to_position_calls_off_its_stop(sp2: Door) -> None:
    sp2.sp2_status("CLOSED").durations(20, 20).line_busy()
    m = sp2.mark()
    sp2.position(0.5).wait(5200).free_line(6000)
    assert sp2.transmits(m) == []
    m = sp2.mark()
    sp2.open().wait(1000)
    assert sp2.transmits(m, codes=False) == [
        "DOOR_ACTION nibble=1 byte1=1 byte2=1",
        "DOOR_ACTION nibble=1 byte1=0 byte2=1",
    ]


def test_busy_line_warning_starts_over_after_the_queue_empties(sp2: Door) -> None:
    """A collision long after the queue emptied without sending is a new wait, not a 5 s one."""
    sp2.line_busy()
    m = sp2.mark()
    sp2.light("TOGGLE").wait(1000).light("TOGGLE").wait(10000)
    sp2.light().wait(100)
    assert sp2.logs("Line busy for 5s", m) == []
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
        "1000 GET_STATUS nibble=0 byte1=0 byte2=0 code=0",
        "1150 GET_OPENINGS nibble=0 byte1=0 byte2=0 code=1",
        *(
            f"{1300 + 150 * kind} GET_PAIRED_DEVICES nibble={kind} byte1=0 byte2=0 code={kind + 2}"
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
        "GET_STATUS nibble=0 byte1=0 byte2=0",
        "GET_OPENINGS nibble=0 byte1=0 byte2=0",
        *(f"GET_PAIRED_DEVICES nibble={kind} byte1=0 byte2=0" for kind in range(5)),
    ]


def test_sync_asks_for_paired_devices_while_openings_reads_zero(sp2: Door) -> None:
    """A door never opened answers 0 openings, which reads as unknown: the paired device counts
    are still asked for."""
    sp2.sp2_status("CLOSED").openings(0)
    m = sp2.mark()
    sp2.sync_pass()
    sp2.wait(1000)
    assert sp2.transmits(m, codes=False) == [
        "GET_OPENINGS nibble=0 byte1=0 byte2=0",
        *(f"GET_PAIRED_DEVICES nibble={kind} byte1=0 byte2=0" for kind in range(5)),
    ]


def answer_sync(sp2: Door) -> None:
    sp2.sp2_status("CLOSED").openings(12)
    for kind in range(5):
        sp2.paired(kind, 1)


def test_sync_the_opener_answers_keeps_the_rolling_code(sp2: Door) -> None:
    """When the opener answers, the code is fine: nothing to jump."""
    m = sp2.mark()
    sp2.sync_start().sync_pass()
    sp2.wait(1500)
    answer_sync(sp2)
    assert not sp2.sync_pass()
    assert sp2.transmits(m)[0] == "GET_STATUS nibble=0 byte1=0 byte2=0 code=0"
    assert sp2.logs("rolling code", m) == []


def test_unanswered_sync_moves_the_code_on_once_before_the_retry(sp2: Door) -> None:
    """The counter is saved to flash only now and then, so after a crash it can be behind codes
    the opener already accepted, and the opener then ignores us. Silence on a retry is that sign:
    the code jumps ahead by 60 once, before the retry's queries."""
    sp2.sync_start().sync_pass()
    sp2.wait(1500)
    m = sp2.mark()
    sp2.sync_pass()
    sp2.wait(1500)
    sp2.sync_pass()
    sp2.wait(1500)
    sent = sp2.transmits(m)
    assert sent[0] == "GET_STATUS nibble=0 byte1=0 byte2=0 code=67"
    assert sent[7] == "GET_STATUS nibble=0 byte1=0 byte2=0 code=74"
    assert [e.text for e in sp2.logs("rolling code", m)] == [
        "W No answer to the sync, moving the rolling code on by 60"
    ]


def test_unrequested_status_between_sync_passes_keeps_the_code(sp2: Door) -> None:
    sp2.sync_start().sync_pass()
    sp2.wait(1500).sp2_status("CLOSED")
    m = sp2.mark()
    sp2.sync_pass()
    sp2.wait(1500)
    assert sp2.transmits(m)[0] == "GET_OPENINGS nibble=0 byte1=0 byte2=0 code=7"
    assert sp2.logs("rolling code", m) == []


@pytest.mark.parametrize("answered", [True, False])
def test_later_sync_moves_the_code_on_only_if_unanswered(
    sp2: Door, answered: bool
) -> None:
    sp2.sync_start().sync_pass()
    sp2.wait(1500).sync_pass()  # unanswered: the first sync jumps
    sp2.wait(1500)
    answer_sync(sp2)
    assert not sp2.sync_pass()
    sp2.openings(0)  # a sync() later in the same boot
    m = sp2.mark()
    sp2.sync_start().sync_pass()
    sp2.wait(500)
    if answered:
        sp2.openings(12)
    sp2.sync_pass()
    sp2.wait(500)
    jumped = [e.text for e in sp2.logs("rolling code", m)]
    assert jumped == (
        []
        if answered
        else ["W No answer to the sync, moving the rolling code on by 60"]
    )


def test_clear_all_paired_devices_sends_everything_spaced(sp2: Door) -> None:
    """The four clears, then a status and the five paired device counts, 150 ms apart."""
    m = sp2.mark()
    sp2.clear_paired(0).wait(2000)
    assert sp2.timed_transmits(m) == [
        *(
            f"{1000 + 150 * i} CLEAR_PAIRED_DEVICES nibble={i} byte1=0 byte2=0 code={i}"
            for i in range(4)
        ),
        "1600 GET_STATUS nibble=0 byte1=0 byte2=0 code=4",
        *(
            f"{1750 + 150 * kind} GET_PAIRED_DEVICES nibble={kind} byte1=0 byte2=0 code={kind + 5}"
            for kind in range(5)
        ),
    ]


def test_clear_one_kind_of_paired_devices(sp2: Door) -> None:
    m = sp2.mark()
    sp2.clear_paired(2).wait(1000)  # keypads
    assert sp2.transmits(m, codes=False) == [
        "CLEAR_PAIRED_DEVICES nibble=1 byte1=0 byte2=0",
        "GET_STATUS nibble=0 byte1=0 byte2=0",
        "GET_PAIRED_DEVICES nibble=2 byte1=0 byte2=0",
    ]


@pytest.mark.parametrize(("on", "second"), [(True, 1), (False, 0)], ids=["on", "off"])
def test_learn_sends_its_pair_then_status(sp2: Door, on: bool, second: int) -> None:
    m = sp2.mark()
    sp2.learn(on).wait(1000)
    assert sp2.timed_transmits(m) == [
        "1000 LEARN nibble=0 byte1=0 byte2=0 code=0",
        f"1150 LEARN nibble={second} byte1=0 byte2=0 code=1",
        "1300 GET_STATUS nibble=0 byte1=0 byte2=0 code=2",
    ]


def test_close_at_closed_cancels_a_queued_open(sp2: Door) -> None:
    """A Close that sends nothing, as the door is closed, still calls off an Open waiting on a
    busy line, as a Stop at rest does."""
    sp2.sp2_status("CLOSED").line_busy()
    m = sp2.mark()
    sp2.open().close()
    sp2.free_line(1000)
    assert sp2.transmits(m) == []


def test_repeated_close_by_toggle_moves_the_door_once(sp2: Door) -> None:
    """Without obstruction sensors a Close goes out as a TOGGLE. Two of them on a busy line are
    one Close, not a toggle that cancels the other."""
    sp2.sp2_status("OPEN").line_busy()
    m = sp2.mark()
    sp2.close().close()
    sp2.free_line(1000)
    assert sp2.transmits(m, codes=False) == [
        "DOOR_ACTION nibble=2 byte1=1 byte2=1",
        "DOOR_ACTION nibble=2 byte1=0 byte2=1",
    ]


def test_close_replacing_a_queued_move_to_position_calls_off_its_stop(
    sp2: Door,
) -> None:
    """The Close goes out in place of the move, and the move's timer must not stop it halfway."""
    sp2.sp2_status("CLOSED").durations(20, 20).line_busy()
    sp2.position(0.5)
    m = sp2.mark()
    sp2.sp2_status("STOPPED").close().free_line(300)
    sp2.sp2_status("CLOSING").wait(15000)
    assert [
        t for t in sp2.transmits(m, codes=False) if t.startswith("DOOR_ACTION")
    ] == [
        "DOOR_ACTION nibble=2 byte1=1 byte2=1",
        "DOOR_ACTION nibble=2 byte1=0 byte2=1",
    ]


def test_evicted_light_takes_its_toggle_and_reads_the_status(sp2: Door) -> None:
    """A door command evicts the oldest other command from a full queue: a light ON goes with the
    TOGGLE behind it, and the status is read back."""
    sp2.sp2_status("CLOSED").line_busy()
    m = sp2.mark()
    sp2.light(True).light("TOGGLE")
    queue_ttc(sp2, range(QUEUE_SIZE - 2))
    sp2.open()
    assert [e.text for e in sp2.logs("queue full", m)] == [
        "W Dropping LIGHT: queue full",
        "W Dropping LIGHT: queue full",
    ]
    sp2.free_line((QUEUE_SIZE + 2) * 150)
    assert sp2.transmits(m, codes=False) == [
        "DOOR_ACTION nibble=1 byte1=1 byte2=1",
        "DOOR_ACTION nibble=1 byte1=0 byte2=1",
        *(
            f"SET_TTC nibble=0 byte1=0 byte2={seconds}"
            for seconds in range(QUEUE_SIZE - 2)
        ),
        "GET_STATUS nibble=0 byte1=0 byte2=0",
    ]


def test_action_that_waited_too_long_in_a_long_queue_is_dropped(sp2: Door) -> None:
    """Checked before each packet, not only after a failed send: a light queued behind another
    command, with the line free just before 5 s, goes stale while it waits for the gap."""
    sp2.line_busy()
    m = sp2.mark()
    sp2.sp2_command(SET_TTC).light(True)
    sp2.wait(4950).free_line(1000)
    assert sp2.transmits(m, codes=False) == [
        "SET_TTC nibble=0 byte1=0 byte2=0",
        "GET_STATUS nibble=0 byte1=0 byte2=0",
    ]


def test_full_queue_keeps_a_queued_door_command(sp2: Door) -> None:
    """A door command makes room by evicting the oldest non-door entry, never a door command."""
    sp2.sp2_status("CLOSED").line_busy()
    m = sp2.mark()
    sp2.open()
    queue_ttc(sp2, range(QUEUE_SIZE - 1))
    sp2.toggle()
    assert [e.text for e in sp2.logs("queue full", m)] == [
        "W Dropping SET_TTC: queue full"
    ]
    sp2.free_line((QUEUE_SIZE + 4) * 150)
    assert sp2.transmits(m, codes=False)[:4] == [
        "DOOR_ACTION nibble=1 byte1=1 byte2=1",
        "DOOR_ACTION nibble=1 byte1=0 byte2=1",
        "DOOR_ACTION nibble=2 byte1=1 byte2=1",
        "DOOR_ACTION nibble=2 byte1=0 byte2=1",
    ]


def test_door_command_into_a_full_queue_evicts_a_query_first(sp2: Door) -> None:
    """A query is safe to ask again, so it makes room before any action does."""
    sp2.sp2_status("CLOSED").line_busy()
    m = sp2.mark()
    sp2.sp2_command(SET_TTC, 0, 0, 0).query_status()
    queue_ttc(sp2, range(1, QUEUE_SIZE - 1))
    sp2.open()
    assert [e.text for e in sp2.logs("queue full", m)] == [
        "W Dropping GET_STATUS: queue full"
    ]
    sp2.free_line((QUEUE_SIZE + 2) * 150)
    assert sp2.transmits(m, codes=False) == [
        "DOOR_ACTION nibble=1 byte1=1 byte2=1",
        "DOOR_ACTION nibble=1 byte1=0 byte2=1",
        *(
            f"SET_TTC nibble=0 byte1=0 byte2={seconds}"
            for seconds in range(QUEUE_SIZE - 1)
        ),
    ]


def test_door_command_into_a_full_queue_keeps_a_light_when_a_query_can_go(
    sp2: Door,
) -> None:
    sp2.sp2_status("CLOSED").line_busy()
    m = sp2.mark()
    sp2.light(True)
    queue_ttc(sp2, range(QUEUE_SIZE - 2))
    sp2.sp2_command(GET_OPENINGS).open()
    assert [e.text for e in sp2.logs("queue full", m)] == [
        "W Dropping GET_OPENINGS: queue full"
    ]
    sp2.free_line((QUEUE_SIZE + 2) * 150)
    assert "LIGHT nibble=1 byte1=0 byte2=0" in sp2.transmits(m, codes=False)


@pytest.mark.parametrize("name", ["LIGHT", "LOCK"])
def test_evicted_light_or_lock_is_read_back(sp2: Door, name: str) -> None:
    """With only actions queued, a door command evicts the oldest light or lock command, and
    its state is read back once a packet has freed a slot."""
    sp2.sp2_status("CLOSED").line_busy()
    m = sp2.mark()
    getattr(sp2, name.lower())(True)
    queue_ttc(sp2, range(QUEUE_SIZE - 1))
    sp2.open()
    assert [e.text for e in sp2.logs("queue full", m)] == [
        f"W Dropping {name}: queue full"
    ]
    sp2.free_line((QUEUE_SIZE + 3) * 150)
    sent = sp2.transmits(m, codes=False)
    assert sent[-1] == "GET_STATUS nibble=0 byte1=0 byte2=0"
    assert not any(t.startswith(name) for t in sent)


def test_light_dropped_from_a_full_queue_is_read_back(sp2: Door) -> None:
    sp2.line_busy()
    m = sp2.mark()
    queue_ttc(sp2, range(QUEUE_SIZE))
    sp2.light(True)
    assert [e.text for e in sp2.logs("queue full", m)] == [
        "W Dropping LIGHT: queue full"
    ]
    sp2.free_line((QUEUE_SIZE + 2) * 150)
    assert sp2.transmits(m, codes=False)[-1] == "GET_STATUS nibble=0 byte1=0 byte2=0"


def test_eviction_never_splits_a_learn_pair(sp2: Door) -> None:
    """The learn pair goes as a whole when a door command needs its room."""
    sp2.sp2_status("CLOSED").line_busy()
    m = sp2.mark()
    sp2.learn(True)  # LEARN 0, LEARN 1 and a GET_STATUS
    queue_ttc(sp2, range(QUEUE_SIZE - 3))
    sp2.open()  # evicts the GET_STATUS
    sp2.toggle()  # then the learn pair, together
    assert [e.text for e in sp2.logs("queue full", m)] == [
        "W Dropping GET_STATUS: queue full",
        "W Dropping LEARN: queue full",
        "W Dropping LEARN: queue full",
    ]
    sp2.free_line((QUEUE_SIZE + 4) * 150)
    assert not any(t.startswith("LEARN") for t in sp2.transmits(m))


def test_clear_all_with_a_door_and_a_light_queued_drops_nothing(sp2: Door) -> None:
    """The largest realistic burst fits: a clear of all paired devices with a door and a light
    command waiting on a busy line."""
    sp2.sp2_status("CLOSED").line_busy()
    m = sp2.mark()
    sp2.open().light(True).clear_paired(0)
    assert sp2.logs("queue full", m) == []
    sp2.free_line(QUEUE_SIZE * 150 + 1000)
    assert sp2.transmits(m, codes=False) == [
        "DOOR_ACTION nibble=1 byte1=1 byte2=1",
        "DOOR_ACTION nibble=1 byte1=0 byte2=1",
        "LIGHT nibble=1 byte1=0 byte2=0",
        *(f"CLEAR_PAIRED_DEVICES nibble={i} byte1=0 byte2=0" for i in range(4)),
        "GET_STATUS nibble=0 byte1=0 byte2=0",
        *(f"GET_PAIRED_DEVICES nibble={kind} byte1=0 byte2=0" for kind in range(5)),
    ]


def test_release_waits_its_gap_when_the_loop_time_is_older(sp2: Door) -> None:
    """A loop pass that goes by a time read before the last packet was stamped does not wrap the
    gap: the release still waits its full 150 ms."""
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().transmit().transmit_at(5).wait(1000)
    assert sp2.timed_transmits(m) == [
        "1000 DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "1150 DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
    ]


def test_action_is_not_stale_when_the_loop_time_is_older(sp2: Door) -> None:
    sp2.line_busy()
    m = sp2.mark()
    sp2.light(True).transmit_at(5)
    assert sp2.logs("waited too long", m) == []
    sp2.free_line(1000)
    assert sp2.transmits(m, codes=False) == ["LIGHT nibble=1 byte1=0 byte2=0"]


def test_delayed_position_close_replacing_a_queued_open_keeps_its_stop(
    sp2_delay: Door,
) -> None:
    """The move's CLOSE is queued only after the closing delay, when its stop timer is already
    armed: the Open it replaces is called off first, so the timer stays."""
    sp2_delay.sp2_status("OPEN").durations(18, 18).closing_delay(5).line_busy()
    sp2_delay.open()
    m = sp2_delay.mark()
    sp2_delay.position(0.5).wait(5000).line_busy(False).transmit()
    sp2_delay.wait(200).sp2_status("CLOSING").wait(12000)
    assert sp2_delay.transmits(m, codes=False)[::2] == [
        "DOOR_ACTION nibble=0 byte1=1 byte2=1",
        "DOOR_ACTION nibble=3 byte1=1 byte2=1",
    ]


@pytest.mark.parametrize(
    ("start", "needed"),
    [("learn", 3), ("leaving learn", 3), ("clear paired devices", 10)],
)
def test_sequence_that_does_not_fit_is_not_started(
    sp2: Door, start: str, needed: int
) -> None:
    """Cut off partway, learn would stay on or the opener be half cleared: nothing is queued."""
    sp2.line_busy()
    queue_ttc(sp2, range(QUEUE_SIZE - needed + 1))
    m = sp2.mark()
    if start == "clear paired devices":
        sp2.clear_paired(0)
    else:
        sp2.learn(start == "learn")
    sp2.free_line(3000)
    assert [t for t in sp2.transmits(m) if not t.startswith("SET_TTC")] == []
    assert [e.text for e in sp2.logs("Command queue full", m)] == [
        f"W Command queue full, not starting {start}: needs {needed}, {needed - 1} free"
    ]


def test_sequence_that_just_fits_goes_out_whole(sp2: Door) -> None:
    sp2.line_busy()
    queue_ttc(sp2, range(QUEUE_SIZE - 3))
    m = sp2.mark()
    sp2.learn(True)
    sp2.free_line(3000)
    assert [
        t for t in sp2.transmits(m, codes=False) if not t.startswith("SET_TTC")
    ] == [
        "LEARN nibble=0 byte1=0 byte2=0",
        "LEARN nibble=1 byte1=0 byte2=0",
        "GET_STATUS nibble=0 byte1=0 byte2=0",
    ]
    assert sp2.logs("Command queue full", m) == []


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


def test_toggle_for_a_close_is_dropped_if_the_door_closes_first(sp2: Door) -> None:
    """A Close sent as TOGGLE never goes out to a door that reports CLOSED before it is sent."""
    sp2.sp2_status("OPEN").line_busy()
    m = sp2.mark()
    sp2.close()
    sp2.sp2_status("CLOSED").free_line(1000)
    assert sp2.transmits(m) == []
