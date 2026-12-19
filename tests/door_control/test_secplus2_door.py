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
QUEUE_SIZE = 24  # Secplus2Door::COMMAND_QUEUE_SIZE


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
    for seconds in range(QUEUE_SIZE + 1):
        sp2.sp2_command(SET_TTC, 0, 0, seconds)
    assert [e.text for e in sp2.logs("queue full", m)] == [
        "W Command queue full, dropping command: SET_TTC"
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
    assert [e.text for e in sp2.logs("Replacing queued", m)] == [
        "D Replacing queued command: LIGHT",
        "D Replacing queued command: LOCK",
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
    for seconds in range(QUEUE_SIZE):
        sp2.sp2_command(SET_TTC, 0, 0, seconds)
    sp2.stop()
    assert [e.text for e in sp2.logs("queue full", m)] == [
        "W Command queue full, dropping command: SET_TTC"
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


def test_stop_at_rest_keeps_the_release_of_a_sent_press(sp2: Door) -> None:
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(50).stop().wait(1000)
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
    ]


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
            "W Line busy too long, dropping command: DOOR_ACTION",
            "W Line busy too long, dropping command: LIGHT",
        ]
        if waited > 5000
        else []
    )


@pytest.mark.parametrize("name", ["LIGHT", "LOCK"])
def test_toggle_behind_a_dropped_command_goes_with_it(sp2: Door, name: str) -> None:
    """ON then TOGGLE means OFF: when the stale ON is dropped, its toggle is too, rather than
    turning the light on."""
    send = getattr(sp2, name.lower())
    sp2.line_busy()
    m = sp2.mark()
    send(True)
    sp2.wait(4000)
    send("TOGGLE")
    sp2.wait(1100).free_line(1000)
    assert sp2.transmits(m) == []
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
    sp2.sync_start().sync_pass()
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
    sp2.sync_start().sp2_status("CLOSED").openings(0)
    m = sp2.mark()
    sp2.sync_pass()
    sp2.wait(1000)
    assert sp2.transmits(m, codes=False) == [
        "GET_OPENINGS nibble=0 byte1=0 byte2=0",
        *(f"GET_PAIRED_DEVICES nibble={kind} byte1=0 byte2=0" for kind in range(5)),
    ]


def test_normal_sync_never_bumps_the_code(sp2: Door) -> None:
    """Each retry finds something answered since the last pass: the codes stay consecutive."""
    m = sp2.mark()
    sp2.sync_start().sync_pass()
    sp2.wait(400).sp2_status("CLOSED")  # status and openings out, the status answered
    assert sp2.sync_pass()
    sp2.wait(1000).openings(12)
    assert sp2.sync_pass()
    for kind in range(5):
        sp2.paired(kind, 1)
    assert not sp2.sync_pass()
    assert sp2.logs("No answer to sync", m) == []
    codes = [int(t.rsplit("code=", 1)[1]) for t in sp2.transmits(m)]
    assert codes == list(range(len(codes)))


def test_stuck_sync_bumps_the_code_once(sp2: Door) -> None:
    """A retry pass that finds nothing answered since the last one moves the rolling code on by
    60, once per sync, even after a status nobody asked for filled in the door state."""
    m = sp2.mark()
    sp2.sync_start().sync_pass()
    sp2.wait(1500).sp2_status("CLOSED")  # all 7 out; only the status is answered
    sp2.sync_pass()  # progress: no bump
    sp2.wait(1500).sync_pass()  # nothing answered: bump
    sp2.wait(1500).sync_pass()  # still nothing: no second bump
    sp2.wait(1500)
    codes = [int(t.rsplit("code=", 1)[1]) for t in sp2.transmits(m)]
    steps = [b - a for a, b in zip(codes, codes[1:], strict=False)]
    assert sorted(set(steps)) == [1, 61] and steps.count(61) == 1
    assert len(sp2.logs("No answer to sync", m)) == 1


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
