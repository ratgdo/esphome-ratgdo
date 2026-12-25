"""Security+ 2.0: ratgdo answering the opener's auto close check as a wall control. Timings
are from a paired 880LMW: countdown at T, check at T+77 ms, Counting at T+173 ms, its answer
at T+225 ms."""

from __future__ import annotations

from collections.abc import Callable

import pytest

from .door import (
    GET_OPENINGS,
    TTC_ANSWER_DELAY_MS as DELAY_MS,
    TTC_ANSWER_PACKET as ANSWER,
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
    answer_times,
    ttc_names,
    ttc_packets,
    ttc_report,
)

ANSWER_LOG = "I Answering the opener's auto close check as a wall control"
PANEL_LOG = "I A wall control answered the opener's auto close check"
# After the opener's check: its Counting report, and a paired wall control's answer
COUNTING_MS = 96
PANEL_MS = 148


def test_retry_check_near_zero_is_answered_after_the_window(sp2: Door) -> None:
    """The opener's second check, about 10 s before zero, is answered DELAY_MS after it, so a
    wall control that is there answers first."""
    ttc_report(sp2, COUNTING)
    t0 = sp2.now
    m = sp2.mark()
    sp2.ttc_check().wait(1000)
    assert ttc_names(sp2, m) == [ANSWER]
    assert answer_times(sp2, m, t0) == [DELAY_MS]
    assert sp2.log_texts("auto close check", m) == [ANSWER_LOG]


def test_wall_control_answer_inside_the_window_suppresses_ours(sp2: Door) -> None:
    ttc_report(sp2, COUNTING)
    m = sp2.mark()
    sp2.ttc_check().wait(PANEL_MS).ttc_state(ACK).wait(60000)
    assert sp2.transmits(m) == []
    assert sp2.log_texts("auto close check", m) == [PANEL_LOG]


def test_earlier_wall_control_answer_does_not_block_a_later_check(sp2: Door) -> None:
    """A wall control that answered once and then went away does not block a later answer."""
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
    """A check while Holding is answered when Counting follows inside the wait."""
    ttc_report(sp2, HOLDING)
    m = sp2.mark()
    sp2.ttc_check().wait(COUNTING_MS).ttc_state(COUNTING).wait(1000)
    assert ANSWER in ttc_names(sp2, m)


def test_own_query_passed_on_is_not_answered(sp2: Door) -> None:
    """ratgdo's own query, relayed by the opener about 160 ms later, is not answered."""
    ttc_report(sp2, COUNTING)
    m = sp2.mark()
    sp2.ttc_hold(False).wait(160).ttc_check().wait(35).ttc_state(COUNTING).wait(60000)
    assert ttc_names(sp2, m) == [STATE_QUERY]
    assert sp2.log_texts("check ignored", m) == [
        "D Auto close check ignored: our own query passed on"
    ]


@pytest.mark.parametrize("wraps", [1, 2, 3])
def test_check_a_16_bit_wrap_after_our_query_is_answered(sp2: Door, wraps: int) -> None:
    """A check a 16-bit wrap after ratgdo's query is not taken for its relay."""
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
    """The opener starting to count: the countdown, its check 77 ms later, then Counting."""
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
    answers = answer_times(sp2, m, t0)
    assert answers == [77 + DELAY_MS]


def test_wall_control_answer_at_countdown_start_suppresses_ours(sp2: Door) -> None:
    ttc_report(sp2, READY)
    m = sp2.mark()
    countdown_start(sp2).wait(PANEL_MS - COUNTING_MS).ttc_state(ACK).wait(60000)
    assert ANSWER not in ttc_names(sp2, m)
    assert sp2.log_texts("auto close check", m) == [PANEL_LOG]


def test_countdown_start_after_a_hold_release_is_answered(sp2: Door) -> None:
    """Counting starting while ratgdo still shows Holding is answered, with no state query."""
    ttc_report(sp2, HOLDING)
    t0 = sp2.now
    m = sp2.mark()
    countdown_start(sp2).wait(1000)
    answers = answer_times(sp2, m, t0)
    assert answers == [77 + DELAY_MS]
    assert STATE_QUERY not in ttc_names(sp2, m)


@pytest.mark.parametrize("state", [READY, HOLDING])
def test_check_answered_when_the_counting_report_is_lost(sp2: Door, state: int) -> None:
    """With the Counting report lost, the countdown before the check still gets it answered."""
    ttc_report(sp2, state)
    t0 = sp2.now
    m = sp2.mark()
    sp2.ttc_countdown(60).wait(77).ttc_check().wait(1000)
    answers = answer_times(sp2, m, t0)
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
    """The countdown, the opener's check 77 ms later, and no Counting report."""
    return door.ttc_countdown(60).wait(77).ttc_check()


@pytest.mark.parametrize(("reply", "label"), [(HOLDING, "Holding"), (READY, "Ready")])
def test_guessed_counting_is_read_back(sp2: Door, reply: int, label: str) -> None:
    """Counting taken from a countdown is read back once, and the reply ends it."""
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


def test_guessed_counting_is_not_read_back_while_a_hold_request_reads_it(
    sp2: Door,
) -> None:
    """The read-back is due 100 ms into the hold request, which asked for the state itself."""
    t0 = counting_guessed(ttc_report(sp2, READY)).now
    sp2.wait(COUNTING_CHECK_MS - 100)
    m = sp2.mark()
    sp2.ttc_hold(True).wait(1000)
    assert ttc_packets(sp2, m, t0) == [f"{COUNTING_CHECK_MS - 100} {STATE_QUERY}"]


def test_guessed_counting_read_back_waits_out_the_window(sp2: Door) -> None:
    """The read-back goes out at least RELAYED_MS after ratgdo's answer."""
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
    """The opener's relay of the read-back query is not answered."""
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
    """A check left unanswered soon after a countdown warns."""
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


@pytest.mark.parametrize(
    ("state", "wait_ms", "label"),
    [
        pytest.param(READY, COUNTDOWN_RECENT_MS, "Ready", id="long-after"),
        pytest.param(DISABLED, 1000, "Disabled", id="disabled"),
    ],
)
def test_unanswered_check_after_a_countdown_logs_at_debug(
    sp2: Door, state: int, wait_ms: int, label: str
) -> None:
    """Long after the countdown, or with TTC turned off, the check is no lost Counting."""
    ttc_report(sp2, COUNTING).ttc_countdown(240).wait(1000)
    ttc_report(sp2, state).wait(wait_ms)
    m = sp2.mark()
    sp2.ttc_check().wait(1000)
    assert sp2.log_texts("Auto close check not answered", m) == [
        f"D Auto close check not answered: the state is {label}"
    ]


def answer_waiting(door: Door) -> Door:
    """ratgdo's answer queued DELAY_MS after the opener's check, behind a busy line."""
    ttc_report(door, COUNTING)
    return door.line_busy().ttc_check().wait(DELAY_MS + 50)


def test_wall_control_answer_after_ours_was_queued_leaves_it(sp2: Door) -> None:
    """The ack only cancels an answer still waiting; one queued goes out while Counting."""
    m = sp2.mark()
    answer_waiting(sp2).ttc_state(ACK).line_busy(False).wait(1000)
    assert ttc_names(sp2, m).count(ANSWER) == 1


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
    """Hold off from ratgdo: the opener's check after a countdown, inside the relay window, is answered."""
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
    answers = answer_times(sp2, m, t0)
    assert answers == [401 + DELAY_MS]


def test_broadcast_between_our_query_and_its_relay_keeps_the_window(sp2: Door) -> None:
    """A countdown while counting does not end the relay window of ratgdo's query."""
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
    """Two answers queued behind a busy line send only one."""
    ttc_report(sp2, COUNTING)
    m = sp2.mark()
    sp2.line_busy().ttc_check().wait(DELAY_MS + 100).ttc_check().wait(DELAY_MS + 100)
    sp2.line_busy(False).wait(1000)
    assert ttc_names(sp2, m).count(ANSWER) == 1


# A paired wall control answering the new check inside its window, or none
WALL_CONTROL = [
    pytest.param(lambda d: d.wait(PANEL_MS).ttc_state(ACK), [], id="wall-control"),
    pytest.param(lambda d: d, [DELAY_MS], id="no-wall-control"),
]


@pytest.mark.parametrize(("then", "answers"), WALL_CONTROL)
def test_answer_queued_before_a_hold_does_not_answer_the_next_check(
    sp2: Door, then: Callable[[Door], Door], answers: list[int]
) -> None:
    """Counting, Holding, Counting again: the answer left queued (behind another packet, so no
    send-time check ran while Holding) is not sent for the new check before its window ends, so a
    wall control there still answers first."""
    ttc_report(sp2, COUNTING).line_busy().sp2_command(GET_OPENINGS)
    sp2.ttc_check().wait(DELAY_MS + 50).ttc_state(HOLDING).wait(1000)
    sp2.ttc_countdown(60).wait(77)
    t0 = sp2.now
    m = sp2.mark()
    sp2.ttc_check().wait(COUNTING_MS).ttc_state(COUNTING)
    sp2.line_busy(False)
    then(sp2.wait(0)).wait(60000)
    assert answer_times(sp2, m, t0) == answers


@pytest.mark.parametrize(("then", "answers"), WALL_CONTROL)
def test_answer_queued_for_one_check_does_not_answer_the_next(
    sp2: Door, then: Callable[[Door], Door], answers: list[int]
) -> None:
    """A second check while still Counting gets its own window: the queued answer waits for it."""
    answer_waiting(sp2)
    t0 = sp2.now
    m = sp2.mark()
    sp2.ttc_check().wait(50).line_busy(False)
    then(sp2).wait(60000)
    assert answer_times(sp2, m, t0) == answers
