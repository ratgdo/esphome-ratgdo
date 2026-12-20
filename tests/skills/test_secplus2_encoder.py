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


def test_a80_off_the_bottom_shows_the_stopped_and_sends_the_queued_close():
    kw = {"stopped_logged": True, "shown_after_report": "STOPPED"}
    assert a80(False, ["OPEN", "STOP", "CLOSE"], shown="CLOSED", **kw)
    assert a80(False, ["OPEN", "STOP", "TOGGLE"], shown="CLOSING", **kw)
    assert not a80(
        False, ["OPEN", "STOP", "CLOSE"], shown="CLOSED", stopped_logged=False
    )
    # the queued Close was dropped: the door stays where the STOPPED left it
    assert not a80(False, ["OPEN", "STOP"], shown="STOPPED", **kw)
    assert not a80(False, ["OPEN", "STOP", "CLOSE", "CLOSE"], shown="CLOSED", **kw)
    # an Open and Close that went out as one Close is not the case under test
    assert not a80(False, ["CLOSE"], shown="STOPPED", **kw)


def test_a80_steps_after_the_report_flip_closed_to_stopped():
    kw = {"after_steps": 3, "stopped_logged": True}
    assert a80(False, ["OPEN", "STOP"], shown="STOPPED", off_bottom_log=True, **kw)
    assert not a80(False, ["OPEN", "STOP"], shown="STOPPED", off_bottom_log=False, **kw)
    assert not a80(
        False,
        ["OPEN", "STOP"],
        shown="STOPPED",
        off_bottom_log=True,
        shown_after_report="STOPPED",
        **kw,
    )
    # the steps off the bottom must leave STOPPED shown, with no Close
    assert not a80(False, ["OPEN", "STOP"], shown="CLOSED", off_bottom_log=True, **kw)
    assert not a80(False, ["OPEN", "STOP"], shown="CLOSING", off_bottom_log=True, **kw)
    assert not a80(
        False, ["OPEN", "STOP", "CLOSE"], shown="STOPPED", off_bottom_log=True, **kw
    )


def test_m1_needs_the_open_alone_closed_and_a_silent_close():
    assert drv.m1_ok("CLOSED", ["OPEN"], [])
    assert not drv.m1_ok("STOPPED", ["OPEN"], [])
    assert not drv.m1_ok("CLOSED", [], [])
    assert not drv.m1_ok("CLOSED", ["OPEN", "STOP"], [])
    assert not drv.m1_ok("CLOSED", ["OPEN"], ["CLOSE"])
    assert not drv.m1_ok("CLOSED", ["OPEN"], ["TOGGLE"])


def test_boot_a80_needs_the_full_sequence_and_closed_at_the_end():
    assert drv.boot_a80_ok(True, ["OPEN", "STOP"], "CLOSED")
    assert not drv.boot_a80_ok(True, ["OPEN"], "CLOSED")  # the STOP was lost
    assert not drv.boot_a80_ok(True, ["OPEN", "STOP"], "OPENING")
    assert not drv.boot_a80_ok(True, ["OPEN", "STOP", "CLOSE"], "CLOSED")
    assert drv.boot_a80_ok(False, ["OPEN", "STOP", "CLOSE"], "CLOSED")
    assert not drv.boot_a80_ok(False, ["OPEN", "CLOSE"], "CLOSED")
    assert not drv.boot_a80_ok(False, ["OPEN", "STOP", "CLOSE"], "STOPPED")
    assert not drv.boot_a80_ok(False, ["OPEN", "STOP"], "CLOSED")


@pytest.mark.parametrize(
    ("name", "off", "want_closed"),
    [
        ("boot3a", 0, True),
        ("boot3b", 1, True),
        ("boot3c", 2, False),
        ("boot3o", None, False),
        ("boot1a", 0, False),  # no direction bit: an old save behaves like main
        ("boot7b", 1, True),
        ("boot2a", 0, False),  # the direction without a calibrated end
        ("boot6b", 1, False),
        ("boot7c", 2, False),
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
    # ratgdo saves no count off an end, so c8b writes one with the run's own bits
    assert drv.boot_case_args("c8b") == {
        "off_steps": 3,
        "saved": True,
        "min_cal": None,
        "want_closed": False,
    }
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


def test_known_min_cal_and_closed_end_follow_the_direction():
    assert drv.known_min_cal(1) == 3
    assert drv.known_min_cal(-1) == 7
    assert drv.closed_end_of([0, 119], 1) == 0
    assert drv.closed_end_of([-120, 0], -1) == 0


def test_parse_bounds_reads_snapped_and_extended_lines():
    snapped = (
        "[I][ratgdo:1324]: Encoder: CLOSED boundary snapped to -1 (min=-1 max=120)"
    )
    extended = (
        "[I][ratgdo:1340]: Encoder: OPEN boundary extended to 121 (min=0 max=121)"
    )
    assert drv.parse_bounds(snapped) == [-1, 120]
    assert drv.parse_bounds(extended) == [0, 121]
    assert (
        drv.parse_bounds(
            "[D][ratgdo:1278]: Encoder: initial upper(max) boundary set to 120"
        )
        is None
    )


def new_run(tmp_path):
    args = argparse.Namespace(
        out=str(tmp_path / "run.txt"), dut="dut", fake="fake", key=None, fake_key=None
    )
    return drv.Run(args)


def test_a_lost_connection_makes_the_verdict_invalid(tmp_path, capsys):
    run = new_run(tmp_path)
    m = run.mark("CASE c1")
    run.ev("A", "API", "connection lost, reconnecting")
    run.verdict("c1", m, True)
    m = run.mark("CASE c2")
    run.verdict("c2", m, True)
    run.f.close()
    out = capsys.readouterr().out
    assert "VERDICT c1: INVALID" in out
    assert "dropped during the case" in out
    assert "VERDICT c2: PASS" in out
    assert drv.connection_lost([(0, "B", "API", "connection lost, reconnecting")])
    assert not drv.connection_lost([(0, "B", "API", "reconnected")])


def test_a80_that_never_goes_out_gives_the_bare_case_name(
    tmp_path, capsys, monkeypatch
):
    run = new_run(tmp_path)

    async def no_a80():
        return False

    async def no_reset(_attempt):
        return None

    async def no_sleep(_seconds):
        return None

    monkeypatch.setattr(run, "a80", no_a80)
    monkeypatch.setattr(drv.asyncio, "sleep", no_sleep)
    assert asyncio.run(run.a80_with_retry("c1", "up=0 after=0", no_reset)) is None
    run.f.close()
    out = capsys.readouterr().out
    assert "CASE c1 up=0 after=0 enc=None try=3" in out
    assert "VERDICT c1: INVALID" in out
    lines = (tmp_path / "run.txt").read_text().splitlines()
    assert drv.case_timeline(lines, "c1")[-1].split("== ")[1].startswith("VERDICT c1:")


def test_cases_need_a_learned_closed_end(tmp_path, capsys):
    run = new_run(tmp_path)
    run.load()  # no state file: a fresh bench
    assert run.closed_end is None
    asyncio.run(run.guarded("c1", run.reset_closed))
    run.f.close()
    out = capsys.readouterr().out
    assert "VERDICT c1: INVALID" in out
    assert "run calib" in out


def test_snapped_ends_are_kept_for_later_runs(tmp_path, capsys):
    run = new_run(tmp_path)
    run.closed_end, run.closed_dir, run.cal = 0, 1, [0, 120]
    run.ev(
        "A",
        "LOG",
        "[I][ratgdo:1335]: Encoder: OPEN boundary snapped to 119 (min=0 max=119)",
    )
    run.ev(
        "A",
        "LOG",
        "[I][ratgdo:1324]: Encoder: CLOSED boundary snapped to -1 (min=-1 max=119)",
    )
    run.sync_bounds()
    assert (run.cal, run.closed_end) == ([-1, 119], -1)
    again = new_run(tmp_path)
    again.load()
    assert (again.cal, again.closed_end, again.closed_dir) == ([-1, 119], -1, 1)
    run.f.close()
    again.f.close()
