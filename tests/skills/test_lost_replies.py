"""Tests for the hardware-test skill's lost_replies.py."""

import lost_replies as lr  # the path comes from conftest.py
import pytest

FAKE = "[I][fake_secplus2:200]: "
RATGDO = "[D][ratgdo_secplus2:173]: "
BOOT = "A SERIAL [I][logger:049]: Log initialized"
# The collision of ratgdo#1060: STATUS and GET_OPENINGS on the line together
SENT_STATUS = f"A SERIAL {RATGDO}Encode rolling=0011195 fixed=0000123539 data=00000080"
HEARD_STATUS = (
    f"B LOG {FAKE}RX rc=70037 id=00123539 cmd=080 nib=0 b1=00 b2=00 t=155126 pulse=1302"
)
STATUS = f"B LOG {FAKE}TX rc=8264 cmd=081 nib=1 b1=60 b2=03 t=155288 re=70037"
GOT_STATUS = f"A SERIAL {RATGDO}received rolling=0002048 fixed=0000a5a5a5 data=03600181"
# the line after it, all that is left when the serial log garbles the first
GARBLED_STATUS = f"A SERIAL {RATGDO}cmd=081 (STATUS) byte2=03 byte1=60 nibble=1"
SENT_OPENINGS = (
    f"A SERIAL {RATGDO}Encode rolling=0011196 fixed=0400123539 data=0000008b"
)
HEARD_OPENINGS = (
    f"B LOG {FAKE}RX rc=70038 id=00123539 cmd=48b nib=0 b1=00 b2=00 t=155325"
)
OPENINGS = f"B LOG {FAKE}TX rc=8265 cmd=48c nib=0 b1=04 b2=d2 t=155504 re=70038"
GOT_OPENINGS = (
    f"A SERIAL {RATGDO}received rolling=0002049 fixed=0400a5a5a5 data=d204008c"
)
SYNC = [
    BOOT,
    SENT_STATUS,
    HEARD_STATUS,
    SENT_OPENINGS,
    STATUS,
    HEARD_OPENINGS,
    GOT_STATUS,
    OPENINGS,
    GOT_OPENINGS,
]


def reset(t=153600):
    return f"B LOG {FAKE}RATGDO RESET t={t}, 0 pending replies dropped"


# A main build that answered every query
GOOD_BOOT = (reset(), *SYNC)


@pytest.fixture
def score(monkeypatch, tmp_path, capsys):
    """Runs main() on a PR timeline and a main one: its exit code and output."""

    def _score(pr, main=GOOD_BOOT):
        for name, lines in (("pr", pr), ("main", main)):
            text = "".join(f"{100 + i}.000 {x}\n" for i, x in enumerate(lines))
            (tmp_path / name).write_text(text)
        argv = ["--pr", str(tmp_path / "pr"), "--main", str(tmp_path / "main")]
        monkeypatch.setattr("sys.argv", ["lost_replies.py", *argv])
        with pytest.raises(SystemExit) as stop:
            lr.main()
        out = capsys.readouterr()
        return stop.value.code, out.out + out.err

    return _score


def without(*gone):
    return [reset(), *(line for line in SYNC if line not in gone)]


def test_a_collision_is_reported_with_both_packets_and_the_time(score):
    code, out = score(without(GOT_STATUS))
    assert code == 1
    assert "PR: 1 of 2 answers lost, in 1 boots" in out
    assert (
        "STATUS sent 162 ms after the opener heard GET_STATUS; "
        "ratgdo's GET_OPENINGS was heard 37 ms after it began"
    ) in out
    assert "main: 0 of 2 answers lost" in out


# ratgdo's codes can repeat after a reset, so 70038 is also a query of this boot
@pytest.mark.parametrize("rolling", [21, 70038])
def test_a_reply_to_a_query_from_before_the_reset_is_not_lost(score, rolling):
    stale = f"B LOG {FAKE}TX rc=8201 cmd=48c nib=0 b1=01 b2=41 t=153630 re={rolling}"
    code, out = score([reset(), stale, *SYNC])
    assert code == 0
    assert "PR: 0 of 2 answers lost" in out


def test_a_reply_cut_off_by_the_next_reset_is_not_lost(score):
    code, out = score([*without(GOT_OPENINGS), reset(155900), *SYNC])
    assert code == 0
    assert "PR: 0 of 3 answers lost, in 2 boots" in out


def test_an_echo_of_ratgdos_own_packet_is_not_the_reply(score):
    echo = GOT_STATUS.replace("received", "received mine")
    code, out = score([echo if x == GOT_STATUS else x for x in without()])
    assert code == 1
    assert "PR: 1 of 2 answers lost" in out


def test_a_loss_wins_over_a_query_it_cannot_judge(score):
    code, out = score([*without(GOT_STATUS), reset(160000), BOOT])
    assert code == 1
    assert "PR: 1 of 2 answers lost, in 1 boots" in out
    assert "cannot judge:\n" in out
    assert "pr boot 2: judged 0 of 0 queries" in out


@pytest.mark.parametrize("end", [(reset(160000),), (reset(160000), BOOT, BOOT)])
def test_a_boot_that_is_not_in_the_log_does_not_hide_a_loss(score, end):
    code, out = score([*without(GOT_STATUS), *end], main=SYNC)
    assert code == 1
    assert "pr boot 1: STATUS sent 162 ms" in out
    assert f"pr boot 2: {len(end) - 1} ratgdo boots after 1 RATGDO" in out
    assert "main boot 0: 1 ratgdo boots after 0 RATGDO RESET lines" in out


def test_a_query_from_between_the_reset_line_and_the_reboot_does_not_count(score):
    # the same code again after the boot, and the old answer never came
    old = [HEARD_STATUS.replace("155126", "153610"), STATUS.replace("8264", "8201")]
    old[1] = old[1].replace("155288", "153760")
    code, out = score([reset(), *old, *SYNC])
    assert code == 0
    assert "PR: 0 of 2 answers lost" in out
    # its lines came late, so it looks like this boot's
    code, out = score([reset(), BOOT, *old, *SYNC[1:]])
    assert code == 2
    assert "PR: 0 of 1 answers lost" in out


def test_a_code_the_fake_used_before_it_restarted_proves_nothing(score):
    # its STATUS got through, then it restarted and sent the same code again
    again = [
        SENT_STATUS.replace("11195", "11197"),
        HEARD_STATUS.replace("70037", "70039").replace("155126", "9000"),
        STATUS.replace("70037", "70039").replace("155288", "9160"),
    ]
    code, out = score([*without(), *again, *["A SERIAL [D][x:1]: y"] * 3])
    assert code == 2
    assert "pr boot 1: the fake opener restarted" in out


def test_what_comes_after_the_end_of_the_capture_is_not_judged(score):
    later = [HEARD_STATUS.replace("70037", "70039"), STATUS.replace("70037", "70039")]
    code, out = score([*without(), "A SERIAL capture ended", *later])
    assert code == 0
    assert "PR: 0 of 2 answers lost" in out


def test_an_earlier_line_does_not_pair_with_a_garbled_one(score):
    # an earlier STATUS left only its first line, this one only its second
    earlier = GOT_STATUS.replace("2048", "2047")
    lines = [GARBLED_STATUS if x == GOT_STATUS else x for x in without()]
    code, out = score([*lines[:3], earlier, *lines[3:]])
    assert code == 2
    assert "PR: 0 of 1 answers lost" in out


@pytest.mark.parametrize(
    "lines",
    [
        without(SENT_STATUS, GOT_STATUS),  # not in ratgdo's log
        without(HEARD_STATUS, STATUS, GOT_STATUS),  # the opener did not hear it
        without(STATUS, GOT_STATUS),  # no answer
        # the serial log garbled ratgdo's first line about the reply
        [GARBLED_STATUS if x == GOT_STATUS else x for x in without()],
        without(GOT_OPENINGS),  # ratgdo's log stops before the reply could show
        # the serial log stops there, and the API log cannot show what it misses
        [*without(GOT_OPENINGS), *["A LOG [D][sensor:094]: Uptime"] * 4],
        # both lines about the query are missing, its answer is there
        without(SENT_STATUS, HEARD_STATUS, GOT_STATUS),
    ],
)
def test_a_query_that_cannot_be_judged_does_not_pass(score, lines):
    code, out = score(lines)
    assert code == 2
    assert "PR: 0 of 1 answers lost" in out
    assert "pr boot 1: judged 1 of 2 queries" in out


@pytest.mark.parametrize(
    ("lines", "why"),
    [
        (SYNC, "pr boot 0: 1 ratgdo boots after 0 RATGDO RESET lines"),
        ([*without(), *SYNC], "2 ratgdo boots"),
        ([*without(), reset(160000)], "0 ratgdo boots"),
        ([*SYNC, reset(160000), *SYNC], "pr boot 0: 1 ratgdo boots"),
        ([reset(), BOOT], "PR: 0 of 0 answers lost"),
        # the first boot has all its answers, the second sent no query
        ([*without(), reset(160000), BOOT], "PR: 0 of 2 answers lost, in 1 boots"),
    ],
)
def test_a_timeline_that_cannot_tell_does_not_pass(score, lines, why):
    code, out = score(lines)
    assert code == 2
    assert why in out
