"""Tests for the hardware-test skill's lost_replies.py."""

import lost_replies as lr  # the path comes from conftest.py
import pytest

FAKE = "[I][fake_secplus2:200]: "
RATGDO = "[D][ratgdo_secplus2:173]: "
BOOT = "A SERIAL [I][logger:049]: Log initialized"
# The collision of ratgdo#1060: STATUS and GET_OPENINGS on the line together
SENT_STATUS = f"A SERIAL {RATGDO}Encode rolling=0011195 fixed=0000123539 data=00000080"
HEARD_STATUS = f"B LOG {FAKE}RX rc=70037 id=00123539 cmd=080 nib=0 b1=00 b2=00 t=155126"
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
COLLISION = [line for line in SYNC if line != GOT_STATUS]


def reset(t=153600):
    return f"B LOG {FAKE}RATGDO RESET t={t}, 0 pending replies dropped"


@pytest.fixture
def score(monkeypatch, tmp_path, capsys):
    """Runs main() on a PR timeline and a main one: its exit code and output."""

    def _score(pr, main=(reset(), *SYNC)):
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


def test_a_collision_is_a_lost_reply_with_both_packets_and_the_time(score):
    code, out = score([reset(), *COLLISION])
    assert code == 1
    assert "PR: 1 of 2 queries lost their reply, in 1 boots" in out
    assert (
        "STATUS sent 162 ms after the opener heard GET_STATUS; "
        "ratgdo's GET_OPENINGS was heard 37 ms after it began"
    ) in out
    assert "main: 0 of 2 queries lost their reply" in out


# ratgdo's codes can repeat after a reset, so 70038 is also a query of this boot
@pytest.mark.parametrize("rolling", [21, 70038])
def test_a_reply_to_a_query_from_before_the_reset_is_not_lost(score, rolling):
    stale = f"B LOG {FAKE}TX rc=8201 cmd=48c nib=0 b1=01 b2=41 t=153630 re={rolling}"
    code, out = score([reset(), stale, *SYNC])
    assert code == 0
    assert "PR: 0 of 2 queries" in out
    assert "1 replies to queries from before the boot, not counted" in out


def test_an_old_reply_does_not_hide_a_lost_one(score):
    stale = f"B LOG {FAKE}TX rc=8201 cmd=081 nib=1 b1=60 b2=03 t=153630 re=21"
    got = [GOT_STATUS.replace("2048", "2009"), GARBLED_STATUS]
    code, out = score([reset(), stale, BOOT, *got, *COLLISION[1:]])
    assert code == 1
    assert "PR: 1 of 2 queries" in out


def test_a_reply_cut_off_by_the_next_reset_is_not_lost(score):
    cut = [line for line in SYNC if line != GOT_OPENINGS]
    code, out = score([reset(), *cut, reset(155530), *SYNC])
    assert code == 0
    assert "PR: 0 of 3 queries lost their reply, in 2 boots" in out
    assert "1 queries cut off by the next reset" in out


def test_a_report_nobody_asked_for_is_counted_apart(score):
    motor = f"B LOG {FAKE}TX rc=8266 cmd=284 nib=0 b1=00 b2=00 t=156000"
    code, out = score([reset(), *SYNC[:-1], motor, SYNC[-1]])
    assert code == 0
    assert "1 lost packets that were no reply" in out


@pytest.mark.parametrize("missing", [SENT_STATUS, STATUS])
def test_a_gap_in_a_log_does_not_pass(score, missing):
    code, out = score([reset(), *(line for line in COLLISION if line != missing)])
    assert code == 2
    assert "PR: 0 of 1 queries" in out
    assert "1 queries with no answer sent, or missing from ratgdo's log" in out


def test_a_query_the_opener_did_not_hear_does_not_pass(score):
    gone = (HEARD_STATUS, STATUS, GOT_STATUS)
    code, out = score([reset(), *(line for line in SYNC if line not in gone)])
    assert code == 1
    assert "1 queries the opener did not hear" in out


def test_the_api_copy_of_a_packet_does_not_hide_a_lost_one(score):
    twice = GOT_OPENINGS.replace("SERIAL", "LOG")
    lines = [line for line in SYNC if line != GOT_OPENINGS]
    code, out = score([reset(), *lines, twice, "A SERIAL the capture goes on"])
    assert code == 1
    assert "OPENINGS sent 179 ms after the opener heard GET_OPENINGS; no ratgdo" in out


def test_a_garbled_received_line_is_not_a_lost_reply(score):
    lines = [GARBLED_STATUS if line == GOT_STATUS else line for line in SYNC]
    code, out = score([reset(), *lines])
    assert code == 0
    assert "PR: 0 of 2 queries" in out


@pytest.mark.parametrize(
    ("lines", "why"),
    [
        (SYNC, "no RATGDO RESET line"),
        ([reset(), *SYNC, *SYNC], "ratgdo booted 2 times after reset 1"),
        ([reset(), BOOT, BOOT.replace("Log", "x")], "no packet from ratgdo"),
        ([reset(), *SYNC[1:]], "no answered query"),
    ],
)
def test_a_timeline_that_cannot_tell_is_refused(score, lines, why):
    code, out = score(lines)
    assert code == 2
    assert why in out
