"""Tests for the hardware-test skill's secplus2_encoder.py: packet decoding, verdicts and case names."""

import argparse
import asyncio

import pytest
import secplus2_encoder as drv  # the path comes from conftest.py

# ratgdo's own lines at Verbose, as the run records them (client id 0x123456)
OPEN_PRESS = (
    "[D][ratgdo_secplus2:281]: Encode rolling=0000885 fixed=0200123456 data=01010180"
)
OPEN_RELEASE = (
    "[D][ratgdo_secplus2:281]: Encode rolling=0000885 fixed=0200123456 data=01000180"
)
STOP_PRESS = (
    "[D][ratgdo_secplus2:281]: Encode rolling=0000886 fixed=0200123456 data=01010380"
)
CLOSE_PRESS = (
    "[D][ratgdo_secplus2:281]: Encode rolling=0000887 fixed=0200123456 data=01010080"
)
GET_STATUS = (
    "[D][ratgdo_secplus2:281]: Encode rolling=0000888 fixed=0000123456 data=00000080"
)
RX_STOPPED = "[D][ratgdo_secplus2:243]: cmd=081 (STATUS) byte2=02 byte1=00 nibble=3"
RX_PAIRED = (
    "[D][ratgdo_secplus2:243]: cmd=308 (PAIRED_DEVICES) byte2=03 byte1=00 nibble=0"
)


def ev(tag, text, kind="LOG", t=0.0):
    return (t, tag, kind, text)


def test_decode_tx_names_the_door_action_and_press():
    assert drv.decode_tx(OPEN_PRESS) == "rc=2181 DOOR OPEN press"
    assert drv.decode_tx(OPEN_RELEASE) == "rc=2181 DOOR OPEN release"
    assert drv.decode_tx(STOP_PRESS) == "rc=2182 DOOR STOP press"
    assert drv.decode_tx(GET_STATUS) == "rc=2184 GET_STATUS"


def test_decode_tx_ignores_other_lines():
    assert drv.decode_tx("[D][ratgdo:165]: Door state=CLOSED") is None


def test_decode_rx_names_the_door_of_a_status():
    assert drv.decode_rx(RX_STOPPED) == "STATUS door=STOPPED"
    assert drv.decode_rx(RX_PAIRED) == "PAIRED_DEVICES"
    assert drv.decode_rx("cmd=081") is None


def test_presses_count_each_press_once_and_only_ratgdo_lines():
    events = [
        ev("A", OPEN_PRESS),
        ev("A", OPEN_RELEASE),
        ev("A", GET_STATUS),
        ev("B", STOP_PRESS),  # not ratgdo's
        ev("A", STOP_PRESS),
        ev("A", CLOSE_PRESS),
    ]
    assert drv.door_presses(events) == ["OPEN", "STOP", "CLOSE"]
    assert drv.door_presses(events, since=4) == ["STOP", "CLOSE"]


def test_door_states_come_from_the_ratgdo_tag_only():
    events = [
        ev("A", "[D][ratgdo:165]: Door state=CLOSING"),
        ev("A", "[D][other:1]: Door state=OPEN"),
        ev("B", "[D][ratgdo:165]: Door state=OPEN"),
        ev("A", "[D][ratgdo:165]: Door state=CLOSED"),
    ]
    assert drv.door_states(events) == ["CLOSING", "CLOSED"]


def a80(keep_closed, presses, **kw):
    args = {
        "shown": "CLOSED",
        "shown_after_report": "CLOSED",
        "after_steps": 0,
        "never_left_log": True,
        "off_bottom_log": False,
        "stopped_logged": False,
    }
    args.update(kw)
    return drv.a80_ok(keep_closed, presses, **args)


def test_a80_kept_closed_needs_the_mark_and_no_close():
    assert a80(True, ["OPEN", "STOP"])
    assert not a80(True, ["OPEN", "STOP", "CLOSE"])
    assert not a80(True, ["OPEN", "STOP"], never_left_log=False)
    assert not a80(True, ["OPEN", "STOP"], shown="STOPPED")


def test_a80_off_the_bottom_shows_the_stopped():
    assert a80(False, ["OPEN", "STOP", "CLOSE"], shown="CLOSED", stopped_logged=True)
    assert not a80(False, ["OPEN", "STOP"], shown="STOPPED", stopped_logged=False)
    # an Open and Close that went out as one Close is not the case under test
    assert not a80(False, ["CLOSE"], shown="STOPPED", stopped_logged=True)


def test_a80_steps_after_the_report_flip_closed_to_stopped():
    kw = {"after_steps": 3, "stopped_logged": True, "shown": "STOPPED"}
    assert a80(False, ["OPEN", "STOP"], off_bottom_log=True, **kw)
    assert not a80(False, ["OPEN", "STOP"], off_bottom_log=False, **kw)
    assert not a80(
        False, ["OPEN", "STOP"], off_bottom_log=True, shown_after_report="STOPPED", **kw
    )


@pytest.mark.parametrize(
    ("name", "off", "want_closed"),
    [
        ("boot3a", 0, True),
        ("boot3b", 1, True),
        ("boot3c", 2, False),
        ("boot3o", None, False),
        ("boot1a", 0, False),  # no direction bit: an old save behaves like main
        ("boot7b", 1, True),
    ],
)
def test_boot_case_names(name, off, want_closed):
    args = drv.boot_case_args(name)
    assert args["off_steps"] == off
    assert args["want_closed"] is want_closed
    assert args["saved"] is True
    assert args["min_cal"] == int(name[4])


def test_boot_cases_on_the_firmware_s_own_save():
    assert drv.boot_case_args("bootreal")["want_closed"] is True
    assert drv.boot_case_args("bootrealrev")["want_closed"] is True
    assert drv.boot_case_args("bootold")["want_closed"] is False
    assert drv.boot_case_args("c8b") == {"off_steps": 3, "want_closed": False}
    with pytest.raises(ValueError):
        drv.boot_case_args("boot3x")


@pytest.mark.parametrize(
    ("cal", "closed_dir", "off", "expected"),
    [
        ([0, 120], 1, 0, (0, 120, 0)),
        ([0, 120], 1, 1, (0, 120, 1)),
        ([0, 120], 1, None, (0, 120, 120)),
        ([-120, 0], -1, 1, (-120, 0, -1)),
        ([-120, 0], -1, 2, (-120, 0, -2)),
        ([-120, 0], -1, None, (-120, 0, -120)),
    ],
)
def test_saved_count_steps_off_the_closed_end(cal, closed_dir, off, expected):
    assert drv.saved_count(cal, closed_dir, off) == expected


def test_check_cases_stops_before_anything_runs():
    drv.check_cases(["calib", "c1", "c6", "c7s", "c9", "m1", "sleep2.5"], serial=False)
    drv.check_cases(["boot3b", "bootreal", "c8a"], serial=True)
    with pytest.raises(SystemExit, match="unknown case 'c10'"):
        drv.check_cases(["calib", "c10"], serial=True)
    with pytest.raises(SystemExit, match="--serial-port"):
        drv.check_cases(["calib", "boot3b"], serial=False)


def test_case_timeline_decodes_both_sides_from_case_to_verdict():
    lines = [
        "100.000 H MARK CASE calib",
        "100.500 H MARK VERDICT calib: PASS",
        "200.000 H MARK CASE c1 up=0 after=0 closed_dir=1 try=0",
        f"200.062 A LOG {OPEN_PRESS}  => TX rc=2181 DOOR OPEN press",
        "200.147 B LOG [I][fake_secplus2:224]: RX rc=2181 id=00123456 DOOR OPEN press",
        "200.200 B LOG [D][api:1]: unrelated",
        f"201.607 A LOG {RX_STOPPED}  => RX STATUS door=STOPPED",
        "201.637 A LOG [D][ratgdo:078]: Door never left CLOSED, showing its STOPPED as CLOSED",
        "201.700 A LOG [D][ratgdo:999]: unrelated",
        "201.800 A ST cover:Door pos=0.000 op=IDLE",
        "207.000 H MARK VERDICT c1: PASS presses=['OPEN', 'STOP']",
        "207.100 H MARK c1: note after the verdict",
        "208.000 H MARK ensure_closed: state=CLOSED",
    ]
    out = drv.case_timeline(lines, "c1")
    assert out == [
        "  0.000  == CASE c1 up=0 after=0 closed_dir=1 try=0",
        "  0.062  A TX rc=2181 DOOR OPEN press",
        "  0.147  B    RX rc=2181 id=00123456 DOOR OPEN press",
        "  1.607  A RX STATUS door=STOPPED",
        "  1.637  A    [ratgdo:078]: Door never left CLOSED, showing its STOPPED as CLOSED",
        "  1.800  A ST cover:Door pos=0.000 op=IDLE",
        "  7.000  == VERDICT c1: PASS presses=['OPEN', 'STOP']",
        "  7.100  == c1: note after the verdict",
    ]
    with pytest.raises(SystemExit, match="no case c2"):
        drv.case_timeline(lines, "c2")


def test_parse_saved_pref_reads_the_dut_line():
    line = (
        "[I][fakeenc:115]: saved encoder pref min=-120 max=0 last=-1 min_cal=3 "
        "max_cal=1 ok=1"
    )
    assert drv.parse_saved_pref(line) == {
        "min": -120,
        "max": 0,
        "last": -1,
        "min_cal": 3,
        "max_cal": 1,
        "ok": 1,
    }
    failed = line.replace("ok=1", "ok=0")
    assert drv.parse_saved_pref(failed)["ok"] == 0
    assert drv.parse_saved_pref("[D][ratgdo:165]: Door state=CLOSED") is None


def test_boot_capture_needs_a_clean_exit_and_a_door_state():
    boot = [
        "[I][app:100]: Running through setup()",
        "[D][ratgdo:165]: Door state=STOPPED",
        "[D][ratgdo:165]: Door state=CLOSED",
    ]
    assert drv.boot_states(boot) == ["STOPPED", "CLOSED"]
    assert drv.boot_capture_ok(0, boot)
    assert not drv.boot_capture_ok(1, boot)
    assert not drv.boot_capture_ok(None, boot)
    assert not drv.boot_capture_ok(0, boot[:1])
    assert not drv.boot_capture_ok(0, [])


def test_a_setup_error_makes_the_case_invalid(tmp_path, capsys):
    args = argparse.Namespace(
        out=str(tmp_path / "run.txt"), dut="dut", fake="fake", key=None, fake_key=None
    )
    run = drv.Run(args)

    async def fails_in_setup():
        raise drv.SetupError("could not reset to CLOSED at the closed end")

    async def fails_after_verdict():
        run.verdict("c1", len(run.events), True)
        raise drv.SetupError("A not connected for cover close")

    asyncio.run(run.guarded("m1", fails_in_setup))
    asyncio.run(run.guarded("c1", fails_after_verdict))
    run.f.close()
    out = capsys.readouterr().out
    assert "VERDICT m1: INVALID" in out
    assert "(could not reset to CLOSED at the closed end)" in out
    assert out.count("VERDICT c1:") == 1
    assert "c1: setup failed after the verdict (A not connected" in out
