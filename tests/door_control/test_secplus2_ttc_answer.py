"""Security+ 2.0 auto close check with the real Secplus2Door: when counting starts the opener asks
for the TTC state on its own (before it reports Counting), asks again about 10 s before the
countdown ends if nothing answered, and turns auto close off when no TTC wall control answers.
ratgdo answers as a wall control does (TTC_STATE byte1 0x01), DELAY_MS after the check and only
if no wall control answered meanwhile, only while Counting, and never to its own query passed on
by the opener. Timings are from a paired 880LMW: the opener's countdown at T, its check at
T+77 ms, Counting at T+173 ms and the wall control's answer at T+225 ms."""

from __future__ import annotations

import pytest

from .door import (
    TTC_ANSWER_DELAY_MS as DELAY_MS,
    TTC_COUNTDOWN_RECENT_MS as COUNTDOWN_RECENT_MS,
    TTC_COUNTING_CHECK_MS as COUNTING_CHECK_MS,
    TTC_DISABLED as DISABLED,
    TTC_ENABLED_COUNTING as COUNTING,
    TTC_ENABLED_HOLDING as HOLDING,
    TTC_ENABLED_READY as READY,
    TTC_QUERY_PACKET as STATE_QUERY,
    TTC_RELAYED_QUERY_MS as RELAYED_MS,
    TTC_REPLY_MS as REPLY_MS,
    TTC_WALL_CONTROL_ACK as ACK,
    Door,
    ttc_names,
    ttc_packets,
    ttc_report,
)

ANSWER = "TTC_STATE nibble=1 byte1=1 byte2=0"
ANSWER_LOG = "I Answering the opener's auto close check as a wall control"
PANEL_LOG = "I A wall control answered the opener's auto close check"
# After the opener's check: its Counting report, and a paired wall control's answer
COUNTING_MS = 96
PANEL_MS = 148


def test_retry_check_near_zero_is_answered(sp2: Door) -> None:
    """The opener's second check, about 10 s before the countdown ends, when the first went
    unanswered."""
    ttc_report(sp2, COUNTING)
    m = sp2.mark()
    sp2.ttc_check().wait(1000)
    assert ttc_names(sp2, m) == [ANSWER]
    assert sp2.log_texts("auto close check", m) == [ANSWER_LOG]


def test_answer_goes_out_after_the_window(sp2: Door) -> None:
    """DELAY_MS after the check, so a wall control that is there answers first."""
    ttc_report(sp2, COUNTING)
    t0 = sp2.now
    m = sp2.mark()
    sp2.ttc_check().wait(1000)
    assert [e.t - t0 for e in sp2.since(m, "tx")] == [DELAY_MS]


def test_wall_control_answer_inside_the_window_suppresses_ours(sp2: Door) -> None:
    ttc_report(sp2, COUNTING)
    m = sp2.mark()
    sp2.ttc_check().wait(PANEL_MS).ttc_state(ACK).wait(60000)
    assert sp2.transmits(m) == []
    assert sp2.log_texts("auto close check", m) == [PANEL_LOG]


def test_earlier_wall_control_answer_does_not_block_a_later_check(sp2: Door) -> None:
    """A wall control answered one check, then went away (unpaired after a flash): the next
    check is answered, so auto close keeps working."""
    ttc_report(sp2, COUNTING)
    sp2.ttc_check().wait(PANEL_MS).ttc_state(ACK).wait(60000)
    m = sp2.mark()
    sp2.ttc_check().wait(1000)
    assert ttc_names(sp2, m) == [ANSWER]


def test_wall_control_answer_after_ours_changes_nothing(sp2: Door) -> None:
    """A slow wall control answers after ratgdo did: both went out; nothing is resent."""
    ttc_report(sp2, COUNTING)
    m = sp2.mark()
    sp2.ttc_check().wait(DELAY_MS + 50).ttc_state(ACK).wait(60000)
    assert ttc_names(sp2, m) == [ANSWER]


def test_counting_ending_inside_the_window_answers_nothing(sp2: Door) -> None:
    ttc_report(sp2, COUNTING)
    m = sp2.mark()
    sp2.ttc_check().wait(100).ttc_state(HOLDING).wait(1000)
    assert sp2.transmits(m) == []


def test_ready_check_held_before_counting_answers_nothing(sp2: Door) -> None:
    ttc_report(sp2, READY)
    m = sp2.mark()
    sp2.ttc_check().wait(COUNTING_MS).ttc_state(HOLDING).wait(1000)
    assert sp2.transmits(m) == []


@pytest.mark.parametrize("state", [READY, HOLDING, DISABLED])
def test_check_while_not_counting_is_not_answered(sp2: Door, state: int) -> None:
    """Ready included: no Counting follows, so the check was no counting start."""
    ttc_report(sp2, state)
    m = sp2.mark()
    sp2.ttc_check().wait(1000)
    assert sp2.transmits(m) == []


def test_check_when_hold_released_is_answered(sp2: Door) -> None:
    """A check that came while Holding is answered when Counting follows inside the window:
    counting starting is when the opener checks."""
    ttc_report(sp2, HOLDING)
    m = sp2.mark()
    sp2.ttc_check().wait(COUNTING_MS).ttc_state(COUNTING).wait(1000)
    assert ANSWER in ttc_names(sp2, m)


def test_own_query_passed_on_is_not_answered(sp2: Door) -> None:
    """ratgdo's own TTC_GET_STATE comes back from the opener with its id about 160 ms later,
    before its Counting reply: that is no check."""
    ttc_report(sp2, COUNTING)
    m = sp2.mark()
    sp2.ttc_hold(False).wait(160).ttc_check().wait(35).ttc_state(COUNTING).wait(60000)
    assert ttc_names(sp2, m) == [STATE_QUERY]


@pytest.mark.parametrize("wraps", [1, 2, 3])
def test_check_a_16_bit_wrap_after_our_query_is_answered(sp2: Door, wraps: int) -> None:
    """A check exactly wraps * 65536 ms after ratgdo's own query is the opener's own, not that
    query passed on: a 16-bit timestamp would take it for one and leave it unanswered."""
    ttc_report(sp2, COUNTING)
    sp2.ttc_hold(False).wait(100).ttc_state(COUNTING)
    query = sp2.since(0, "tx")[-1]  # the hold request's state query
    assert query.text.startswith(STATE_QUERY)
    sent = query.t
    sp2.wait(sent + wraps * 65536 - sp2.now)
    m = sp2.mark()
    sp2.ttc_check().wait(1000)
    assert ttc_names(sp2, m) == [ANSWER]


def test_check_after_the_relay_window_is_answered(sp2: Door) -> None:
    ttc_report(sp2, COUNTING)
    m = sp2.mark()
    sp2.ttc_hold(False).wait(100).ttc_state(COUNTING)
    sp2.wait(RELAYED_MS).ttc_check().wait(1000)
    assert ttc_names(sp2, m) == [STATE_QUERY, ANSWER]


def test_wall_control_ack_is_not_a_state(sp2: Door) -> None:
    ttc_report(sp2, COUNTING)
    m = sp2.mark()
    sp2.ttc_state(ACK)
    assert sp2.since(m, "publish") == []


def countdown_start(door: Door) -> Door:
    """The opener starting to count, as it does on the wire: the countdown, its check 77 ms later,
    then Counting COUNTING_MS after the check."""
    return (
        door.ttc_countdown(60)
        .wait(77)
        .ttc_check()
        .wait(COUNTING_MS)
        .ttc_state(COUNTING)
    )


def test_countdown_start_check_is_answered(sp2: Door) -> None:
    ttc_report(sp2, READY)
    t0 = sp2.now
    m = sp2.mark()
    countdown_start(sp2).wait(1000)
    answers = [e.t - t0 for e in sp2.since(m, "tx") if e.text.startswith(ANSWER)]
    assert answers == [77 + DELAY_MS]


def test_wall_control_answer_at_countdown_start_suppresses_ours(sp2: Door) -> None:
    ttc_report(sp2, READY)
    m = sp2.mark()
    countdown_start(sp2).wait(PANEL_MS - COUNTING_MS).ttc_state(ACK).wait(60000)
    assert ANSWER not in ttc_names(sp2, m)
    assert sp2.log_texts("auto close check", m) == [PANEL_LOG]


def test_countdown_start_after_a_hold_release_is_answered(sp2: Door) -> None:
    """A wall control released the hold, so ratgdo still shows Holding when the opener starts
    counting: the countdown, the opener's check 77 ms later, then Counting. No state query of
    ratgdo's goes out in between, so the check is not taken for that query passed on."""
    ttc_report(sp2, HOLDING)
    t0 = sp2.now
    m = sp2.mark()
    countdown_start(sp2).wait(1000)
    answers = [e.t - t0 for e in sp2.since(m, "tx") if e.text.startswith(ANSWER)]
    assert answers == [77 + DELAY_MS]
    assert STATE_QUERY not in ttc_names(sp2, m)


@pytest.mark.parametrize("state", [READY, HOLDING])
def test_check_answered_when_the_counting_report_is_lost(sp2: Door, state: int) -> None:
    """On the bench the opener's Counting report was lost in garbage on the line just after its
    check: the countdown before the check says counting started, so the check is still answered
    and the opener does not turn auto close off at zero."""
    ttc_report(sp2, state)
    t0 = sp2.now
    m = sp2.mark()
    sp2.ttc_countdown(60).wait(77).ttc_check().wait(1000)
    answers = [e.t - t0 for e in sp2.since(m, "tx") if e.text.startswith(ANSWER)]
    assert answers == [77 + DELAY_MS]
    assert sp2.published(m)[0] == "ttc Counting"


def test_check_answered_near_zero_when_the_counting_report_is_lost(sp2: Door) -> None:
    """The opener's second check, about 10 s before zero, is answered too."""
    ttc_report(sp2, READY)
    sp2.ttc_countdown(60).wait(77).ttc_check().wait(DELAY_MS + 10).wait(50000)
    m = sp2.mark()
    sp2.ttc_check().wait(1000)
    assert ttc_names(sp2, m) == [ANSWER]


def test_zero_countdown_while_ready_answers_nothing(sp2: Door) -> None:
    """A zero countdown is no counting start: Ready stays, and a check after it is not answered."""
    ttc_report(sp2, READY)
    m = sp2.mark()
    sp2.ttc_countdown(0).wait(77).ttc_check().wait(1000)
    assert sp2.transmits(m) == []
    assert "ttc Counting" not in sp2.published(m)


def counting_guessed(door: Door) -> Door:
    """Counting taken from the countdown, the opener's check 77 ms later, and its Counting report
    lost."""
    return door.ttc_countdown(60).wait(77).ttc_check()


@pytest.mark.parametrize(("reply", "label"), [(HOLDING, "Holding"), (READY, "Ready")])
def test_guessed_counting_is_read_back(sp2: Door, reply: int, label: str) -> None:
    """Counting taken from a countdown is a guess: with no report from the opener, the state is
    read once, COUNTING_CHECK_MS after the check, and the reply ends the guess."""
    ttc_report(sp2, READY)
    t0 = sp2.now
    m = sp2.mark()
    counting_guessed(sp2).wait(COUNTING_CHECK_MS + REPLY_MS).ttc_state(reply).wait(
        60000
    )
    assert ttc_packets(sp2, m, t0) == [
        f"{77 + DELAY_MS} {ANSWER}",
        f"{77 + COUNTING_CHECK_MS} {STATE_QUERY}",
    ]
    assert sp2.published(m)[-2:] == [f"ttc {label}", "countdown -1"]


def test_guessed_counting_read_back_waits_out_the_window(sp2: Door) -> None:
    """The read-back goes out at least RELAYED_MS after ratgdo's answer, so it can not be taken
    for the opener's check, nor the opener's check for it."""
    ttc_report(sp2, READY)
    t0 = sp2.now
    m = sp2.mark()
    counting_guessed(sp2).wait(5000)
    sent = [e.t - t0 for e in sp2.since(m, "tx")]
    assert sent == [77 + DELAY_MS, 77 + COUNTING_CHECK_MS]
    assert sent[1] - sent[0] >= RELAYED_MS


def test_counting_report_cancels_the_read_back(sp2: Door) -> None:
    """The opener's own Counting report, as when nothing is lost: no read-back."""
    ttc_report(sp2, READY)
    m = sp2.mark()
    countdown_start(sp2).wait(60000)
    assert ttc_names(sp2, m) == [ANSWER]


def test_read_back_relayed_is_not_answered(sp2: Door) -> None:
    """The opener passes the read-back query on about 160 ms later: taken for that, not for a
    check, so nothing more is answered."""
    ttc_report(sp2, READY)
    m = sp2.mark()
    counting_guessed(sp2).wait(COUNTING_CHECK_MS + 160).ttc_check().wait(60000)
    assert ttc_names(sp2, m) == [ANSWER, STATE_QUERY]
    assert sp2.log_texts("Auto close check ignored", m) == [
        "D Auto close check ignored: our own query passed on"
    ]


def test_guessed_counting_read_back_is_not_resent(sp2: Door) -> None:
    """One read, not retried: the opener's next report settles it anyway."""
    ttc_report(sp2, READY)
    m = sp2.mark()
    counting_guessed(sp2).wait(120000)
    assert ttc_names(sp2, m) == [ANSWER, STATE_QUERY]


@pytest.mark.parametrize(("state", "label"), [(READY, "Ready"), (HOLDING, "Holding")])
def test_unanswered_check_after_a_countdown_warns(
    sp2: Door, state: int, label: str
) -> None:
    """The opener counted a moment ago and ratgdo does not show Counting: its report may be lost,
    and unanswered the opener turns auto close off at zero."""
    ttc_report(sp2, COUNTING).ttc_countdown(240).wait(1000)
    ttc_report(sp2, state).wait(30000)
    m = sp2.mark()
    sp2.ttc_check().wait(1000)
    assert sp2.log_texts("Auto close check not answered", m) == [
        f"W Auto close check not answered: the state is {label} after a countdown"
    ]


@pytest.mark.parametrize(
    ("state", "label"), [(READY, "Ready"), (HOLDING, "Holding"), (DISABLED, "Disabled")]
)
def test_unanswered_check_with_no_countdown_logs_at_debug(
    sp2: Door, state: int, label: str
) -> None:
    """No countdown seen: most likely another device asking for the state, nothing wrong."""
    ttc_report(sp2, state)
    m = sp2.mark()
    sp2.ttc_check().wait(1000)
    assert sp2.log_texts("Auto close check not answered", m) == [
        f"D Auto close check not answered: the state is {label}"
    ]


def test_unanswered_check_long_after_a_countdown_logs_at_debug(sp2: Door) -> None:
    ttc_report(sp2, COUNTING).ttc_countdown(240).wait(1000)
    ttc_report(sp2, READY).wait(COUNTDOWN_RECENT_MS)
    m = sp2.mark()
    sp2.ttc_check().wait(1000)
    assert sp2.log_texts("Auto close check not answered", m) == [
        "D Auto close check not answered: the state is Ready"
    ]


def test_unanswered_check_while_disabled_after_a_countdown_logs_at_debug(
    sp2: Door,
) -> None:
    ttc_report(sp2, COUNTING).ttc_countdown(240).wait(1000)
    ttc_report(sp2, DISABLED).wait(1000)
    m = sp2.mark()
    sp2.ttc_check().wait(1000)
    assert sp2.log_texts("Auto close check not answered", m) == [
        "D Auto close check not answered: the state is Disabled"
    ]


def answer_waiting(door: Door) -> Door:
    """ratgdo's answer queued DELAY_MS after the opener's check, behind a busy line."""
    ttc_report(door, COUNTING)
    return door.line_busy().ttc_check().wait(DELAY_MS + 50)


def test_wall_control_answer_while_ours_waits_drops_ours(sp2: Door) -> None:
    m = sp2.mark()
    answer_waiting(sp2).ttc_state(ACK).line_busy(False).wait(1000)
    assert ANSWER not in ttc_names(sp2, m)
    assert sp2.log_texts("Removing queued", m) == ["D Removing queued TTC_STATE"]


@pytest.mark.parametrize("state", [HOLDING, DISABLED])
def test_counting_ending_while_ours_waits_drops_it(sp2: Door, state: int) -> None:
    m = sp2.mark()
    answer_waiting(sp2).ttc_state(state).line_busy(False).wait(1000)
    assert ANSWER not in ttc_names(sp2, m)
    assert sp2.log_texts("Removing queued", m) == ["D Removing queued TTC_STATE"]


def test_answer_waiting_while_still_counting_goes_out(sp2: Door) -> None:
    m = sp2.mark()
    answer_waiting(sp2).wait(2000).line_busy(False).wait(1000)
    assert ttc_names(sp2, m).count(ANSWER) == 1


def test_check_after_a_countdown_inside_the_relay_window_is_answered(sp2: Door) -> None:
    """Hold turned off from ratgdo, as on the bench: ratgdo's state query at 0, the opener's
    Holding reply at +163 ms (ratgdo's hold toggle follows), its countdown at +377 ms, its own check at +401 ms, Counting at +475 ms, no wall control. The
    countdown came after the query, so the check is the opener's own, not the query passed on."""
    ttc_report(sp2, HOLDING)
    q = sp2.mark()
    sp2.ttc_hold(False).wait(20)
    query = sp2.since(q, "tx")[0]
    assert query.text.startswith(STATE_QUERY)
    t0 = query.t
    sp2.wait(t0 + 163 - sp2.now).ttc_state(HOLDING)
    sp2.wait(t0 + 377 - sp2.now).ttc_countdown(60)
    sp2.wait(t0 + 401 - sp2.now)
    m = sp2.mark()
    sp2.ttc_check().wait(t0 + 475 - sp2.now).ttc_state(COUNTING).wait(1000)
    answers = [e.t - t0 for e in sp2.since(m, "tx") if e.text.startswith(ANSWER)]
    assert answers == [401 + DELAY_MS]


def test_relayed_query_is_logged(sp2: Door) -> None:
    ttc_report(sp2, COUNTING)
    m = sp2.mark()
    sp2.ttc_hold(False).wait(160).ttc_check()
    assert sp2.log_texts("check ignored", m) == [
        "D Auto close check ignored: our own query passed on"
    ]


def test_broadcast_between_our_query_and_its_relay_keeps_the_window(sp2: Door) -> None:
    """While counting, ratgdo's own state query (a hold request), then the opener's periodic
    countdown broadcast, then its relay of that query about 160 ms after it: still the query
    passed on, not answered. Only a countdown that starts counting ends the window."""
    ttc_report(sp2, COUNTING)
    q = sp2.mark()
    sp2.ttc_hold(True).wait(20)
    t0 = sp2.since(q, "tx")[0].t
    sp2.wait(t0 + 100 - sp2.now).ttc_countdown(240)
    m = sp2.mark()
    sp2.wait(t0 + 160 - sp2.now).ttc_check().wait(1000)
    assert ANSWER not in ttc_names(sp2, m)
    assert sp2.log_texts("check ignored", m) == [
        "D Auto close check ignored: our own query passed on"
    ]


def test_two_checks_behind_a_busy_line_send_one_answer(sp2: Door) -> None:
    """The opener checks twice, more than DELAY_MS apart, while the line is busy: both answers
    queue, and once the line frees only one goes out."""
    ttc_report(sp2, COUNTING)
    m = sp2.mark()
    sp2.line_busy().ttc_check().wait(DELAY_MS + 100).ttc_check().wait(DELAY_MS + 100)
    sp2.line_busy(False).wait(1000)
    assert ttc_names(sp2, m).count(ANSWER) == 1


def answer_left_over_from_a_hold(door: Door) -> int:
    """ratgdo's answer queued behind a busy line, then Holding and Counting again and a new check
    from the opener, all before the line frees (at +100 ms). Returns when the new check came."""
    answer_waiting(door).ttc_state(HOLDING).ttc_state(COUNTING)
    t1 = door.now
    door.ttc_check().wait(100).line_busy(False)
    return t1


def test_answer_queued_before_a_hold_does_not_answer_the_next_check(sp2: Door) -> None:
    m = sp2.mark()
    t1 = answer_left_over_from_a_hold(sp2)
    sp2.wait(1000)
    answers = [e.t - t1 for e in sp2.since(m, "tx") if e.text.startswith(ANSWER)]
    assert answers == [DELAY_MS]


def test_answer_queued_before_a_hold_leaves_the_next_check_to_a_wall_control(
    sp2: Door,
) -> None:
    m = sp2.mark()
    t1 = answer_left_over_from_a_hold(sp2)
    sp2.wait(t1 + 167 - sp2.now).ttc_state(ACK).wait(1000)
    assert ANSWER not in ttc_names(sp2, m)
