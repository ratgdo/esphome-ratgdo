"""Security+ 2.0 auto close check with the real Secplus2Door: while counting, the opener asks for
the TTC state on its own before it closes, and turns auto close off when no wall control
answers. With the switch on, ratgdo answers as a wall control does (TTC_STATE byte1 0x01), only
while Counting, never to its own query passed on by the opener, and never once another device
answered."""

from __future__ import annotations

import pytest

from .door import (
    TTC_ANSWER_DELAY_MS as DELAY_MS,
    TTC_DISABLED as DISABLED,
    TTC_ENABLED_COUNTING as COUNTING,
    TTC_ENABLED_HOLDING as HOLDING,
    TTC_ENABLED_READY as READY,
    TTC_QUERY_PACKET as STATE_QUERY,
    TTC_RELAYED_QUERY_MS as RELAYED_MS,
    TTC_WALL_CONTROL_ACK as ACK,
    Door,
    ttc_names,
    ttc_report,
)

ANSWER = "TTC_STATE nibble=1 byte1=1 byte2=0"
ANSWER_LOG = "I Answering the opener's auto close check as a wall control"


def counting(door: Door, answer: bool = True) -> Door:
    """Counting with the countdown known, the switch on or off, and the line quiet."""
    return ttc_report(door.ttc_answer(answer), COUNTING)


def test_check_while_counting_is_answered(sp2: Door) -> None:
    counting(sp2)
    m = sp2.mark()
    sp2.ttc_check().wait(1000)
    assert ttc_names(sp2, m) == [ANSWER]
    assert sp2.log_texts("auto close check", m) == [ANSWER_LOG]


def test_answer_waits_for_a_wall_control_first(sp2: Door) -> None:
    """The answer goes out DELAY_MS after the check, so a wall control that is there answers first."""
    counting(sp2)
    t0 = sp2.now
    m = sp2.mark()
    sp2.ttc_check().wait(1000)
    assert [e.t - t0 for e in sp2.since(m, "tx")] == [DELAY_MS]


def test_wall_control_answer_inside_the_window_suppresses_ours(sp2: Door) -> None:
    counting(sp2)
    m = sp2.mark()
    sp2.ttc_check().wait(DELAY_MS - 270).ttc_state(ACK).wait(60000)
    assert sp2.transmits(m) == []
    assert sp2.log_texts("auto close check", m) == [
        "I A wall control answers the opener's auto close check; ratgdo will not"
    ]


def test_switch_turned_off_inside_the_window_answers_nothing(sp2: Door) -> None:
    counting(sp2)
    m = sp2.mark()
    sp2.ttc_check().wait(100).ttc_answer(False).wait(1000)
    assert sp2.transmits(m) == []


def test_counting_ending_inside_the_window_answers_nothing(sp2: Door) -> None:
    counting(sp2)
    m = sp2.mark()
    sp2.ttc_check().wait(100).ttc_state(HOLDING).wait(1000)
    assert sp2.transmits(m) == []


def test_switch_off_answers_nothing(sp2: Door) -> None:
    counting(sp2, answer=False)
    m = sp2.mark()
    sp2.ttc_check().wait(1000)
    assert sp2.transmits(m) == []
    assert sp2.log_texts("auto close check", m) == []


def test_switch_off_again_answers_nothing(sp2: Door) -> None:
    counting(sp2).ttc_answer(False)
    m = sp2.mark()
    sp2.ttc_check().wait(1000)
    assert sp2.transmits(m) == []


@pytest.mark.parametrize("state", [READY, HOLDING, DISABLED])
def test_check_while_not_counting_is_not_answered(sp2: Door, state: int) -> None:
    ttc_report(sp2.ttc_answer(True), state)
    m = sp2.mark()
    sp2.ttc_check().wait(1000)
    assert sp2.transmits(m) == []


def test_own_query_passed_on_is_not_answered(sp2: Door) -> None:
    """ratgdo's own TTC_GET_STATE comes back from the opener with its id about 160 ms later,
    before its Counting reply: that is no check."""
    counting(sp2)
    m = sp2.mark()
    sp2.ttc_hold(False).wait(160).ttc_check().wait(35).ttc_state(COUNTING).wait(60000)
    assert ttc_names(sp2, m) == [STATE_QUERY]


def test_check_after_the_relay_window_is_answered(sp2: Door) -> None:
    counting(sp2)
    m = sp2.mark()
    sp2.ttc_hold(False).wait(100).ttc_state(COUNTING)
    sp2.wait(RELAYED_MS).ttc_check().wait(1000)
    assert ttc_names(sp2, m) == [STATE_QUERY, ANSWER]


def test_wall_control_answer_stops_ratgdo_answering(sp2: Door) -> None:
    """A wall control answered after ratgdo did (it was slower than the delay): it is there, so
    ratgdo does not answer later checks, and the opener never gets two answers again."""
    counting(sp2)
    m = sp2.mark()
    sp2.ttc_check().wait(DELAY_MS + 50).ttc_state(ACK).wait(60000)
    sp2.ttc_check().wait(1000)
    assert ttc_names(sp2, m) == [ANSWER]


def test_wall_control_seen_before_the_check(sp2: Door) -> None:
    counting(sp2).ttc_state(ACK)
    m = sp2.mark()
    sp2.ttc_check().wait(1000)
    assert sp2.transmits(m) == []
    assert sp2.log_texts("auto close check", m) == []


def test_wall_control_seen_is_logged_once(sp2: Door) -> None:
    counting(sp2)
    m = sp2.mark()
    sp2.ttc_state(ACK).ttc_state(ACK)
    assert sp2.log_texts("auto close check", m) == [
        "I A wall control answers the opener's auto close check; ratgdo will not"
    ]


def test_wall_control_ack_is_not_a_state(sp2: Door) -> None:
    counting(sp2)
    m = sp2.mark()
    sp2.ttc_state(ACK)
    assert sp2.since(m, "publish") == []
