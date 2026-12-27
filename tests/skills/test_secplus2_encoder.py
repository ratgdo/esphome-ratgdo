"""Tests for the hardware-test skill's secplus2_encoder.py: packet decoding, verdicts and case names."""

import argparse
import asyncio
from pathlib import Path
import re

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
# the fake's line for each door press it decodes
FAKE_RX = {
    OPEN_PRESS: "[I][fake_secplus2:292]: RX rc=885 id=00123456 DOOR OPEN press",
    STOP_PRESS: "[I][fake_secplus2:292]: RX rc=886 id=00123456 DOOR STOP press",
    CLOSE_PRESS: "[I][fake_secplus2:292]: RX rc=887 id=00123456 DOOR CLOSE press",
}
# and its release line
FAKE_REL = {
    line: rx.replace(" press", " release").replace(":292]", ":293]")
    for line, rx in FAKE_RX.items()
}
RX_STOPPED = "[D][ratgdo_secplus2:243]: cmd=081 (STATUS) byte2=02 byte1=00 nibble=3"
RX_PAIRED = (
    "[D][ratgdo_secplus2:243]: cmd=308 (PAIRED_DEVICES) byte2=03 byte1=00 nibble=0"
)


def ev(tag, text, kind="LOG", t=0.0):
    return (t, tag, kind, text)


def sent(run, line):
    """A press ratgdo logs and the fake decodes."""
    run.ev("A", "LOG", line)
    run.ev("B", "LOG", FAKE_RX[line])
    run.ev("B", "LOG", FAKE_REL[line])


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
        ev("A", CLOSE_PRESS, "SERIAL"),  # a boot capture's copy of the next line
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


@pytest.mark.parametrize(("received", "word"), [(True, "PASS"), (False, "INVALID")])
def test_m1_needs_ratgdo_to_receive_the_stopped(
    tmp_path, capsys, monkeypatch, received, word
):
    run = new_run(tmp_path)

    async def nothing(*_args, **_kwargs):
        return None

    async def cover(verb):
        if verb == "open":
            sent(run, OPEN_PRESS)
            run.ev("A", "LOG", "[D][ratgdo:165]: Door state=CLOSED")

    async def b_action(name, **_values):
        if name == "play":
            run.ev("B", "LOG", "[I][fake_secplus2:160]: STATUS door=STOPPED sent")
            if received:
                run.ev("A", "LOG", RX_STOPPED)

    async def logged(tag, pat, _timeout, since=None):
        return run.has(since or 0, tag, pat)

    monkeypatch.setattr(drv.asyncio, "sleep", nothing)
    monkeypatch.setattr(run, "reset_closed", nothing)
    monkeypatch.setattr(run.a, "cover", cover)
    monkeypatch.setattr(run.b, "action", b_action)
    monkeypatch.setattr(run, "wait_for", logged)
    asyncio.run(run.m1())
    run.f.close()
    assert f"VERDICT m1: {word}" in capsys.readouterr().out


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


def test_case_timeline_keeps_setup_and_subcases_together():
    lines = [
        "100.000 H MARK CASE c7 setup: first run",
        "101.000 H MARK CASE c7 A80 after the settling steps",
        "102.000 H MARK VERDICT c7: FAIL",
        "110.000 H MARK CASE c7 setup: second run",
        "111.000 H MARK CASE c7 A80 after the settling steps",
        "112.000 H MARK VERDICT c7: PASS",
        "200.000 H MARK CASE c5a",
        "201.000 H MARK CASE c5a-up3-before up=3 after=0 (uncalibrated) try=0",
        "202.000 H MARK VERDICT c5a-up3-before: PASS",
        "203.000 H MARK CASE c5a-up3-after up=0 after=3 (uncalibrated) try=0",
        "204.000 H MARK VERDICT c5a-up3-after: PASS",
        "300.000 H MARK CASE c1 up=0 after=0 closed_dir=1 try=0",
    ]
    last = drv.case_timeline(lines, "c7", last=True)
    assert last[0].endswith("CASE c7 setup: second run")
    assert last[-1].endswith("VERDICT c7: PASS")
    c5a = drv.case_timeline(lines, "c5a")
    assert c5a[-1].endswith("VERDICT c5a-up3-after: PASS")
    assert not any("c1" in line for line in c5a)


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


def test_boot_capture_needs_a_clean_exit_one_boot_and_a_door_state():
    boot = [
        "[I][logger:049]: Log initialized",
        "[D][ratgdo:165]: Door state=STOPPED",
        "[D][ratgdo:165]: Door state=CLOSED",
    ]
    assert drv.boot_states(boot) == ["STOPPED", "CLOSED"]
    assert drv.boot_capture_ok(0, boot)
    assert not drv.boot_capture_ok(1, boot)
    assert not drv.boot_capture_ok(None, boot)
    assert not drv.boot_capture_ok(0, boot[:1])
    assert not drv.boot_capture_ok(0, boot[1:])
    assert not drv.boot_capture_ok(0, boot + boot)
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
    assert "setup failed after the verdict (A not connected" in out
    assert run.verdicts == [("m1", "INVALID"), ("c1", "PASS"), ("c1", "INVALID")]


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


@pytest.mark.parametrize(
    ("closed_dir", "early", "settling", "expected"),
    [
        # calib counts up to 119 while opening (dir -1); the bench's c7 settled at -1
        (1, 1, 2, (119, 1, -1)),
        (1, 3, 3, (119, 3, 0)),
        # calibrev counts down to -119
        (-1, 1, 2, (-119, -1, 1)),
        (-1, 3, 3, (-119, -3, 0)),
    ],
)
def test_early_closed_targets_follow_the_count_direction(
    closed_dir, early, settling, expected
):
    assert drv.early_closed_targets(0, closed_dir, early, settling) == expected
    assert drv.count_after(0, 3, -closed_dir) == 3 * closed_dir


def step(n):
    return ev("A", f"[D][ratgdo:1133]: Encoder: step={n} min=0 max=120")


def test_steps_landed_checks_the_window_against_the_stopped():
    before = [step(1), step(2), step(3), ev("A", RX_STOPPED)]
    assert drv.steps_landed(before, 0, 3, True)
    assert not drv.steps_landed(before, 0, 3, False)
    after = [ev("A", RX_STOPPED), step(1), step(2), step(3)]
    assert drv.steps_landed(after, 0, 3, False)
    assert not drv.steps_landed(after, 0, 3, True)
    # a lost step, or no STOPPED received: the stimulus is not there
    assert not drv.steps_landed([step(1), step(2), ev("A", RX_STOPPED)], 0, 3, True)
    assert not drv.steps_landed([step(1)], 0, 1, True)
    # step=-1 is not step=1, nor step=13
    assert not drv.steps_landed([step(-1), step(13), ev("A", RX_STOPPED)], 0, 1, True)
    # the fake's own lines do not count
    assert not drv.steps_landed(
        [ev("B", "Encoder: step=1 "), ev("A", RX_STOPPED)], 0, 1, True
    )


@pytest.mark.parametrize(
    ("case", "need"),
    [
        ("c6", -1),
        ("bootrealrev", -1),
        ("bootreal", 1),
        ("boot3a", 1),
        ("boot7b", -1),
        ("boot2o", 1),
        ("boot1a", None),
        ("boot5c", None),
        ("bootold", None),
        ("c8b", None),
        ("c2", None),
    ],
)
def test_required_closed_dir(case, need):
    assert drv.required_closed_dir(case) == need


def test_a_case_run_against_the_wrong_calibration_is_invalid(tmp_path, capsys):
    run = new_run(tmp_path)
    run.closed_end, run.closed_dir, run.cal = 0, 1, [0, 120]
    asyncio.run(run.run_case("c6"))
    asyncio.run(run.run_case("boot7a"))
    run.f.close()
    out = capsys.readouterr().out
    for name in ("c6-2", "c6-4", "c6-3", "boot7a"):
        assert f"VERDICT {name}: INVALID" in out
    assert "needs calibrev first" in out


UNPAIRED = "[W][fake_secplus2:240]: UNPAIRED: DOOR OPEN rc=885 let go with no press held; ignored"


def test_checked_verdict():
    clean = [
        ev("A", OPEN_PRESS),
        ev("B", FAKE_RX[OPEN_PRESS]),
        ev("B", FAKE_REL[OPEN_PRESS]),
    ]
    assert drv.checked_verdict(True, clean, 0, True) == (True, "")
    assert drv.checked_verdict(False, clean, 0, True) == (False, "")
    assert drv.checked_verdict(None, clean, 0, True) == (None, "")
    # the DUT's log level dropped: no press can be read
    assert drv.checked_verdict(True, clean, 0, False)[0] is None
    lost = [*clean, (0, "B", "API", "connection lost, reconnecting")]
    assert drv.checked_verdict(True, lost, 0, True)[0] is None
    # the fake could not do what the case asked
    void = [*clean, ev("B", "[W][fake_secplus2:1]: VOID: the noise went quiet 2 times")]
    assert drv.checked_verdict(True, void, 0, True)[0] is None
    # an unpaired release fails the case, unless the fake lost a packet
    bad = [*clean, ev("B", UNPAIRED)]
    assert drv.checked_verdict(True, bad, 0, True) == (
        False,
        " (UNPAIRED press / release at the fake)",
    )
    assert drv.checked_verdict(True, bad, 2, True) == (
        False,
        " (UNPAIRED press / release at the fake)",
    )
    assert drv.checked_verdict(True, bad, 4, True) == (True, "")
    # a press the fake timed out waiting to see released fails the case it was sent in
    held = [
        *clean,
        ev(
            "B",
            "[W][fake_secplus2:203]: UNPAIRED: DOOR OPEN press rc=885 never released",
        ),
    ]
    assert drv.checked_verdict(True, held, 0, True) == (
        False,
        " (UNPAIRED press / release at the fake)",
    )
    # a press the fake has not seen released by the verdict fails the case
    unreleased = clean[:2]
    assert drv.checked_verdict(True, unreleased, 0, True) == (
        False,
        " (the fake never saw OPEN rc=885 released)",
    )
    # a release with a rolling code of its own counts, one of another action does not
    later = [*unreleased, ev("B", FAKE_REL[OPEN_PRESS].replace("rc=885", "rc=886"))]
    assert drv.unreleased_presses(later) == []
    other = [*unreleased, ev("B", FAKE_REL[STOP_PRESS])]
    assert drv.unreleased_presses(other) == ["OPEN rc=885"]
    assert drv.unreleased_presses(clean) == []
    garbled = [*bad, ev("B", "[W][fake_secplus2:260]: RX decode failed pulse=1300")]
    assert drv.checked_verdict(True, garbled, 0, True)[0] is None
    # a lost packet is INVALID with no UNPAIRED too
    partial = [
        *clean,
        ev(
            "B",
            "[W][fake_secplus2:256]: RX partial packet dropped (7 bytes) pulse=1300",
        ),
    ]
    assert drv.checked_verdict(True, partial, 0, True)[0] is None


def test_a_dut_press_line_lost_makes_the_verdict_invalid():
    both = [
        ev("A", OPEN_PRESS),
        ev("A", OPEN_RELEASE),
        ev("B", FAKE_RX[OPEN_PRESS]),
        ev("B", "[I][fake_secplus2:292]: RX rc=885 id=00123456 DOOR OPEN release"),
        ev("A", GET_STATUS),
        ev(
            "B",
            "[I][fake_secplus2:319]: RX rc=888 id=00123456 cmd=080 nib=0 b1=00 b2=00",
        ),
        ev("A", STOP_PRESS),
        ev("B", FAKE_RX[STOP_PRESS]),
        ev("B", FAKE_REL[STOP_PRESS]),
    ]
    assert drv.fake_presses(both) == ["OPEN", "STOP"]
    assert drv.checked_verdict(True, both, 0, True) == (True, "")
    assert drv.checked_verdict(False, both, 0, True) == (False, "")
    # the DUT's STOP line never arrived: "no STOP sent" is not proven
    missing = [e for e in both if e[3] != STOP_PRESS]
    assert drv.checked_verdict(True, missing, 0, True) == (
        None,
        " (the DUT's and the fake's door presses differ: a log line was lost)",
    )
    # nor a fake line
    assert drv.checked_verdict(False, both[:-2], 0, True)[0] is None


def test_presses_are_compared_once_the_restarted_dut_logs_again():
    events = [
        ev("A", "restarting, reconnecting", "API"),
        # the DUT is offline: only the fake sees this press
        ev("B", FAKE_RX[OPEN_PRESS]),
        ev("B", FAKE_REL[OPEN_PRESS]),
        ev("A", "sel:Log level Verbose", "ST"),
        ev("A", STOP_PRESS),
        ev("B", FAKE_RX[STOP_PRESS]),
        ev("B", FAKE_REL[STOP_PRESS]),
    ]
    assert drv.press_check_since(events, 0) == 4
    assert drv.checked_verdict(True, events, 0, True) == (True, "")
    # Verbose never came back: nothing to compare
    assert drv.press_check_since(events[:2], 0) is None


def test_fake_rx_lost_counts_skips_overflows_and_only_from_since():
    def skip(n, how="before sync"):
        return ev("B", f"[W][fake_secplus2:246]: RX skipped {n} bytes {how}")

    # reset noise before the header is normal
    assert not drv.fake_rx_lost([skip(3), skip(7, "with no sync")])
    # a lost header leaves the rest of its packet
    assert drv.fake_rx_lost([skip(8)])
    assert drv.fake_rx_lost([skip(17, "with no sync")])
    overflow = ev("B", "[W][fake_secplus2:235]: RX overflow (event 2), bytes lost")
    assert drv.fake_rx_lost([overflow])
    # before the case started: not the case's
    assert not drv.fake_rx_lost([skip(40), overflow], since=2)
    # the DUT's own lines never count
    assert not drv.fake_rx_lost([ev("A", "RX skipped 40 bytes before sync")])


def test_a_dut_not_at_verbose_makes_later_verdicts_invalid(tmp_path, capsys):
    run = new_run(tmp_path)
    run.a.keys = {1: "sel:Log level"}

    class State:
        key = 1
        state = "Debug"

    run.a.on_state(State())
    m = run.mark("CASE c1")
    run.verdict("c1", m, True)
    State.state = "Verbose"
    run.a.on_state(State())
    m = run.mark("CASE c2")
    run.verdict("c2", m, True)
    run.f.close()
    out = capsys.readouterr().out
    assert "VERDICT c1: INVALID" in out
    assert "not Verbose" in out
    assert "VERDICT c2: PASS" in out


def test_uncalibrated_ok_needs_the_full_a80():
    assert drv.uncalibrated_ok(["OPEN", "STOP"], "CLOSED", [])
    assert not drv.uncalibrated_ok(["OPEN", "STOP", "CLOSE"], "CLOSED", [])
    assert not drv.uncalibrated_ok(["OPEN"], "CLOSED", [])
    assert not drv.uncalibrated_ok(["OPEN", "STOP"], "STOPPED", [])
    assert not drv.uncalibrated_ok(["OPEN", "STOP"], "CLOSED", ["CLOSE"])
    assert not drv.uncalibrated_ok(["OPEN", "STOP"], "CLOSED", ["TOGGLE"])


def test_case_timeline_keeps_ratgdo_warnings_and_errors():
    lines = [
        "100.000 H MARK CASE c1 up=0 after=0",
        "100.100 A LOG [W][ratgdo_secplus2:300]: Line busy for 10 s",
        "100.200 A SERIAL [12:00:01.123][E][ratgdo_secplus2:310]: Decode failed",
        "100.300 A LOG [D][ratgdo:999]: unrelated",
        "100.400 A SERIAL [12:00:01.500][D][ratgdo:165]: Door state=CLOSED",
        "101.000 H MARK VERDICT c1: PASS",
    ]
    assert drv.case_timeline(lines, "c1") == [
        "  0.000  == CASE c1 up=0 after=0",
        "  0.100  A    [W][ratgdo_secplus2:300]: Line busy for 10 s",
        "  0.200  A    [E][ratgdo_secplus2:310]: Decode failed",
        "  0.400  A    [ratgdo:165]: Door state=CLOSED",
        "  1.000  == VERDICT c1: PASS",
    ]


def calib_run(tmp_path, monkeypatch, *, drop=False, low=0, min_cal=3, opens=True):
    """A calib against a scripted DUT: the open, the full close and ratgdo's saved calibration."""
    run = new_run(tmp_path)

    async def nothing(*_args, **_kwargs):
        return None

    async def logged(tag, pat, _timeout, since=None):
        # the scripted DUT logs before each wait
        return run.has(since or 0, tag, pat)

    async def cover(verb):
        if verb == "open":
            sent(run, OPEN_PRESS)
            if opens:
                run.ev("A", "LOG", "[D][ratgdo:165]: Door state=OPEN")
            return
        # the full close: both ends learned, at rest at the closed end
        sent(run, CLOSE_PRESS)
        run.a.st["sensor:Encoder"] = f"{low}.0"
        run.a.st["cover:Door"] = "pos=0.000 op=IDLE"
        run.ev("A", "LOG", "[D][ratgdo:165]: Door state=CLOSED")
        run.ev(
            "A",
            "LOG",
            "[D][ratgdo:1278]: Encoder: initial upper(max) boundary set to 120",
        )
        if drop:
            run.ev("A", "API", "connection lost, reconnecting")
        run.ev(
            "A",
            "LOG",
            f"[D][ratgdo:1278]: Encoder: initial lower(min) boundary set to {low}",
        )

    async def action(name, **_values):
        assert name == "read_saved_encoder"
        run.ev(
            "A",
            "LOG",
            f"[I][fakeenc:130]: read encoder pref min={low} max=120 last={low} "
            f"min_cal={min_cal} max_cal=1 ok=1",
        )

    monkeypatch.setattr(drv.asyncio, "sleep", nothing)
    monkeypatch.setattr(run, "wait_settled", nothing)
    monkeypatch.setattr(run.a, "button", nothing)
    monkeypatch.setattr(run.a, "cover", cover)
    monkeypatch.setattr(run.a, "action", action)
    monkeypatch.setattr(run.b, "action", nothing)
    monkeypatch.setattr(run, "wait_for", logged)
    return run


@pytest.mark.parametrize(
    ("kw", "word"),
    [
        ({}, "PASS"),
        ({"drop": True}, "INVALID"),
        # one count short of the fake's 120: a step was lost
        ({"low": 1}, "FAIL"),
        # ratgdo saved reverse_encoder=1 for a calib that counts up while opening
        ({"min_cal": 7}, "FAIL"),
        ({"opens": False}, "FAIL"),
    ],
)
def test_only_a_valid_calibration_keeps_its_ends(
    tmp_path, capsys, monkeypatch, kw, word
):
    run = calib_run(tmp_path, monkeypatch, **kw)
    asyncio.run(run.calib())
    run.f.close()
    out = capsys.readouterr().out
    assert f"VERDICT calib: {word}" in out
    if word == "PASS":
        assert (run.closed_end, run.cal) == (0, [0, 120])
    else:
        assert (run.closed_end, run.cal) == (None, None)


def test_saved_direction_problem():
    saved = {"min": -120, "max": 0, "last": 0, "min_cal": 7, "max_cal": 1, "ok": 1}
    assert drv.saved_direction_problem(saved, [-120, 0], -1) is None
    # the upper end never calibrated
    assert "max_cal 0" in drv.saved_direction_problem(
        {**saved, "max_cal": 0}, [-120, 0], -1
    )
    # a pre-#802 control saves the end bit alone; an #802 build must not
    old = {**saved, "min_cal": 1}
    assert drv.saved_direction_problem(old, [-120, 0], -1, old=True) is None
    assert "pre-#802" in drv.saved_direction_problem(saved, [-120, 0], -1, old=True)
    assert "reverse_encoder" in drv.saved_direction_problem(old, [-120, 0], -1)
    # a boot case wrote the bits: only the ends are checked
    assert drv.saved_direction_problem(old, [-120, 0], 1, ends_only=True) is None
    assert "ends" in drv.saved_direction_problem(old, [-119, 0], 1, ends_only=True)
    assert "reverse_encoder" in drv.saved_direction_problem(saved, [-120, 0], 1)
    assert "ends" in drv.saved_direction_problem(saved, [-119, 0], -1)
    assert "could not be read" in drv.saved_direction_problem(None, [-120, 0], -1)
    assert "could not be read" in drv.saved_direction_problem(
        {**saved, "ok": 0}, [-120, 0], -1
    )


def test_old_firmware_calib_accepts_the_end_bit_alone(tmp_path, capsys, monkeypatch):
    run = calib_run(tmp_path, monkeypatch, min_cal=1)
    run.old = True
    asyncio.run(run.calib())
    run.f.close()
    assert "VERDICT calib: PASS" in capsys.readouterr().out
    assert (run.closed_end, run.cal) == (0, [0, 120])


def cache_run(tmp_path, monkeypatch, line):
    """A run with cached ends [0, 120] whose DUT answers read_saved_encoder with `line`."""
    run = new_run(tmp_path)
    run.closed_end, run.closed_dir, run.cal = 0, 1, [0, 120]
    run.save()
    run.load()

    async def action(name, **_values):
        assert name == "read_saved_encoder"
        if line:
            run.ev("A", "LOG", line)

    async def logged(tag, pat, _timeout, since=None):
        return run.has(since or 0, tag, pat)

    monkeypatch.setattr(run.a, "action", action)
    monkeypatch.setattr(run, "wait_for", logged)
    return run


@pytest.mark.parametrize(
    ("line", "kept"),
    [
        ("read encoder pref min=0 max=120 last=0 min_cal=3 max_cal=1 ok=1", True),
        # the DUT was recalibrated or reflashed since the cache was written
        ("read encoder pref min=-5 max=115 last=0 min_cal=3 max_cal=1 ok=1", False),
        ("read encoder pref min=0 max=120 last=0 min_cal=7 max_cal=1 ok=1", False),
        ("read encoder pref min=0 max=0 last=0 min_cal=0 max_cal=0 ok=0", False),
        (None, False),
    ],
)
def test_cached_ends_need_the_dut_s_saved_calibration(
    tmp_path, capsys, monkeypatch, line, kept
):
    run = cache_run(
        tmp_path, monkeypatch, f"[I][fakeenc:130]: {line}" if line else None
    )
    asyncio.run(run.verify_cache())
    run.f.close()
    if kept:
        assert (run.closed_end, run.cal) == (0, [0, 120])
    else:
        assert (run.closed_end, run.cal) == (None, None)
        assert "rerun calib" in capsys.readouterr().out
        # the dropped ends stay dropped for the next run
        run.load()
        assert run.closed_end is None


def test_an_api_error_makes_the_case_invalid_and_waits_for_the_reconnect(
    tmp_path, capsys, monkeypatch
):
    run = new_run(tmp_path)
    waited = []
    sends = []

    async def nothing(*_args, **_kwargs):
        return None

    async def wait_connected(timeout=60):
        waited.append(timeout)
        return True

    async def fails_mid_send():
        sends.append("close")
        raise drv.APIConnectionError("Connection is closed")

    async def next_case():
        run.verdict("c2", run.mark("CASE c2"), True)

    monkeypatch.setattr(drv.asyncio, "sleep", nothing)
    monkeypatch.setattr(run.a, "wait_connected", wait_connected)
    monkeypatch.setattr(run.b, "wait_connected", wait_connected)
    asyncio.run(run.guarded("c1", fails_mid_send))
    asyncio.run(run.guarded("c2", next_case))
    run.f.close()
    out = capsys.readouterr().out
    assert "VERDICT c1: INVALID" in out
    assert "Connection is closed" in out
    assert "VERDICT c2: PASS" in out
    # sent once, never again; both devices awaited before the next case
    assert sends == ["close"]
    assert len(waited) == 2


def test_sanity_with_no_door_state_is_invalid(tmp_path, capsys):
    run = new_run(tmp_path)
    asyncio.run(run.sanity())
    run.ev("A", "LOG", "[D][ratgdo:165]: Door state=CLOSED")
    asyncio.run(run.sanity())
    run.ev("A", "LOG", "[D][ratgdo:165]: Door state=STOPPED")
    asyncio.run(run.sanity())
    run.f.close()
    out = capsys.readouterr().out
    assert "VERDICT sanity: INVALID" in out
    assert "a door move after connect logs one" in out
    assert "VERDICT sanity: PASS" in out
    assert "VERDICT sanity: FAIL" in out


def test_wait_settled_waits_for_the_uptime(tmp_path, monkeypatch):
    run = new_run(tmp_path)
    seen = []

    async def tick(_seconds):
        seen.append(run.uptime())
        run.a.st["sensor:Uptime"] = {None: "nan", "nan": "75.0"}.get(
            run.a.st.get("sensor:Uptime"), "130.0"
        )

    monkeypatch.setattr(drv.asyncio, "sleep", tick)
    asyncio.run(run.wait_settled())
    run.f.close()
    assert run.uptime() == 130.0
    assert len(seen) == 3


def test_wait_settled_gives_up_as_invalid(tmp_path, monkeypatch):
    run = new_run(tmp_path)
    run.a.st["sensor:Uptime"] = "20.0"

    async def nothing(_seconds):
        return None

    monkeypatch.setattr(drv.asyncio, "sleep", nothing)
    with pytest.raises(drv.SetupError, match="uptime never passed"):
        asyncio.run(run.wait_settled(timeout=0))
    run.f.close()


@pytest.mark.parametrize("missing", [False, True])
def test_verbose_clears_log_ok_unless_established(tmp_path, monkeypatch, missing):
    run = new_run(tmp_path)
    dev = run.a
    assert dev.log_ok

    class Client:
        def select_command(self, _key, _value):
            raise ConnectionError("dropped before the select went out")

    dev.c = Client()
    if not missing:
        dev.ent["sel:Log level"] = argparse.Namespace(key=3)
        with pytest.raises(ConnectionError):
            asyncio.run(dev.verbose())
    else:
        assert not asyncio.run(dev.verbose())
    run.f.close()
    assert not dev.log_ok


def test_lost_steps_names_the_missing_stimulus(tmp_path):
    run = new_run(tmp_path)
    run.closed_dir = -1  # after calibrev the steps off the bottom count down
    run.events = [ev("A", RX_STOPPED), step(-1), step(-2), step(-3)]
    assert run.lost_steps(0, 0, 0, 3) == ""
    assert "did not land before the STOPPED" in run.lost_steps(0, -3, 3, 0)
    run.events = [step(-1), ev("A", RX_STOPPED)]
    assert run.lost_steps(0, -1, 1, 0) == ""
    run.events = [ev("A", RX_STOPPED)]
    assert "to -1 did not land" in run.lost_steps(0, -1, 1, 0)
    run.f.close()


def test_c5_redoes_its_setup_and_needs_ratgdo_closed(tmp_path, capsys, monkeypatch):
    run = new_run(tmp_path)
    setups = []

    async def nothing(*_args, **_kwargs):
        return None

    async def not_seen(*_args, **_kwargs):
        return False

    async def setup():
        setups.append(len(run.events))

    monkeypatch.setattr(drv.asyncio, "sleep", nothing)
    monkeypatch.setattr(run.b, "action", nothing)
    monkeypatch.setattr(run, "wait_for", not_seen)
    monkeypatch.setattr(run, "calibration_reset", setup)
    asyncio.run(run.c5("c5a"))
    run.f.close()
    out = capsys.readouterr().out
    # each subcase sets up again and is INVALID under its own name when CLOSED never arrives
    assert len(setups) == 2
    assert "VERDICT c5a-up3-before: INVALID" in out
    assert "VERDICT c5a-up3-after: INVALID" in out
    assert "ratgdo not CLOSED with a count after the reset" in out


LOADED = "[D][ratgdo:729]: Encoder: loaded cal min=0 max=120 last=3 min_cal=3 max_cal=1"


def test_parse_loaded_cal_reads_ratgdo_s_boot_line():
    assert drv.parse_loaded_cal(["[I][app:100]: Running", LOADED]) == {
        "min": 0,
        "max": 120,
        "last": 3,
        "min_cal": 3,
        "max_cal": 1,
    }
    neg = "[D][ratgdo:729]: Encoder: loaded cal min=-120 max=0 last=-3 min_cal=7 max_cal=1"
    assert drv.parse_loaded_cal([LOADED, neg])["min"] == -120
    assert (
        drv.parse_loaded_cal(["[D][ratgdo:732]: Encoder: no saved calibration"]) is None
    )


def test_loaded_cal_problem_needs_the_line_and_the_written_values():
    want = {"min": 0, "max": 120, "last": 3, "min_cal": 3, "max_cal": 1}
    assert drv.loaded_cal_problem([LOADED], want) is None
    assert drv.loaded_cal_problem([LOADED], None) is None
    assert "no `Encoder: loaded cal`" in drv.loaded_cal_problem([], want)
    assert "not the one written" in drv.loaded_cal_problem(
        [LOADED], {**want, "last": 4}
    )
    # ratgdo's own save: the count at the closed end, and for bootold no direction bit
    assert drv.loaded_cal_problem([LOADED], None, 3) is None
    assert "not the closed end 0" in drv.loaded_cal_problem([LOADED], None, 0)
    assert "direction bit" in drv.loaded_cal_problem([LOADED], None, 3, old=True)
    old = LOADED.replace("min_cal=3", "min_cal=1")
    assert drv.loaded_cal_problem([old], None, 3, old=True) is None


def test_a_boot_without_the_direction_bits_invalidates_the_calibrated_cases(
    tmp_path, capsys
):
    run = new_run(tmp_path)
    run.closed_end, run.closed_dir, run.cal = 0, 1, [0, 120]
    run.partial_cal = True
    run.save()
    run.load()
    assert run.partial_cal
    for case in ("c3", "c7s", "m1", "bootreal"):
        asyncio.run(run.run_case(case))
    run.f.close()
    out = capsys.readouterr().out
    for case in ("c3", "c7s", "m1", "bootreal"):
        assert f"VERDICT {case}: INVALID" in out
    assert "without the direction bits" in out
    assert not drv.needs_full_cal("boot3b")
    assert not drv.needs_full_cal("c5a")


@pytest.mark.parametrize(
    ("loaded", "verdict"),
    [
        ([LOADED, RX_STOPPED], "VERDICT c8b: PASS"),
        ([LOADED.replace("last=3", "last=0"), RX_STOPPED], "VERDICT c8b: INVALID"),
        (
            ["[D][ratgdo:732]: Encoder: no saved calibration", RX_STOPPED],
            "VERDICT c8b: INVALID",
        ),
        # the STOPPED never reached ratgdo at boot
        ([LOADED], "VERDICT c8b: INVALID"),
    ],
)
def test_a_saved_boot_case_trusts_only_the_restored_calibration(
    tmp_path, capsys, monkeypatch, loaded, verdict
):
    run = new_run(tmp_path)
    run.closed_end, run.cal = 0, [0, 120]

    async def nothing(*_args, **_kwargs):
        return None

    async def seen(*_args, **_kwargs):
        return True

    async def a_action(name, **values):
        if name == "set_saved_encoder":
            run.ev(
                "A",
                "LOG",
                f"[I][fakeenc:000]: saved encoder pref min={values['mn']} max={values['mx']} "
                f"last={values['last']} min_cal={values['min_cal']} "
                f"max_cal={values['max_cal']} ok=1",
            )

    async def capture_boot(_name):
        return 0, [BOOT_LOG[0], *loaded, "[D][ratgdo:165]: Door state=STOPPED"]

    monkeypatch.setattr(drv.asyncio, "sleep", nothing)
    monkeypatch.setattr(run, "reset_closed", nothing)
    monkeypatch.setattr(run, "wait_for", seen)
    monkeypatch.setattr(run, "capture_boot", capture_boot)
    monkeypatch.setattr(run.a, "action", a_action)
    monkeypatch.setattr(run.b, "action", nothing)
    asyncio.run(run.boot_case("c8b", **drv.boot_case_args("c8b")))
    run.f.close()
    assert verdict in capsys.readouterr().out


class FakeClient:
    def __init__(self, dev, drop_on_press=False, goodbye=True):
        self.dev, self.drop_on_press, self.goodbye = dev, drop_on_press, goodbye
        self.pressed = []
        self.disconnected = False

    def button_command(self, key):
        self.pressed.append((key, self.dev.closing))
        if self.drop_on_press:
            # the device drops the connection as it restarts, before restart() goes on
            asyncio.get_running_loop().create_task(self.dev.on_stop(self.goodbye))

    async def disconnect(self):
        self.disconnected = True
        await self.dev.on_stop(True)


@pytest.mark.parametrize(
    ("drops", "goodbye", "proven"),
    [(True, True, True), (True, False, False), (False, True, False)],
)
def test_restart_marks_its_own_drop_before_pressing(
    tmp_path, monkeypatch, drops, goodbye, proven
):
    run = new_run(tmp_path)
    dev = run.a
    opens = []
    fake_calls = []

    async def fake_action(name, **_values):
        # before the press: a reply after it reaches a board that is not listening
        fake_calls.append((name, list(dev.c.pressed)))
        run.ev("B", "LOG", "RATGDO RESET t=1, 0 pending replies dropped")

    async def open_(timeout=60):
        opens.append(timeout)
        dev.closing = False
        dev.connected = True

    async def verbose(timeout=5):
        return True

    async def main():
        old = FakeClient(dev, drops, goodbye)
        dev.c, dev.connected = old, True
        dev.said_goodbye = True  # of an earlier restart
        dev.ent["btn:Restart"] = argparse.Namespace(key=9)
        # a reopen task left over from an earlier drop must not race restart's own open()
        stale = asyncio.get_running_loop().create_task(asyncio.sleep(3600))
        dev.reopening = stale
        said_goodbye = await dev.restart()
        return old, stale, said_goodbye

    real_sleep = asyncio.sleep
    monkeypatch.setattr(run.b, "action", fake_action)
    monkeypatch.setattr(dev, "open", open_)
    monkeypatch.setattr(dev, "verbose", verbose)

    async def short_sleep(*_args):
        await real_sleep(0)

    monkeypatch.setattr(drv.asyncio, "sleep", short_sleep)
    old, stale, said_goodbye = asyncio.run(main())
    run.f.close()
    assert fake_calls == [("ratgdo_reset", [])]
    assert old.pressed == [(9, True)]
    assert old.disconnected
    assert stale.cancelled()
    assert opens == [60]
    assert said_goodbye is proven  # its own disconnect is no goodbye of the device
    assert not dev.closing
    assert not any("connection lost" in e[3] for e in run.events)


def test_restart_does_not_press_before_the_fake_confirms_the_reset(
    tmp_path, monkeypatch
):
    run = new_run(tmp_path)
    dev = run.a
    dev.c, dev.connected = FakeClient(dev), True
    # a line from an earlier reset is no confirmation
    run.ev("B", "LOG", "RATGDO RESET t=1, 0 pending replies dropped")
    wait_for = run.wait_for

    async def nothing(*_args, **_kwargs):
        return None

    monkeypatch.setattr(run.b, "action", nothing)
    monkeypatch.setattr(
        run, "wait_for", lambda tag, pat, _, since: wait_for(tag, pat, 0.01, since)
    )
    with pytest.raises(drv.SetupError, match="did not confirm"):
        asyncio.run(dev.restart())
    run.f.close()
    assert dev.c.pressed == []


def test_reopen_retries_when_the_select_fails_on_a_new_drop(tmp_path, monkeypatch):
    run = new_run(tmp_path)
    dev = run.a
    opens = []
    calls = []

    async def nothing(*_args, **_kwargs):
        return None

    async def open_(timeout=60):
        opens.append(timeout)
        dev.connected = True

    async def verbose(timeout=5):
        calls.append(1)
        if len(calls) == 1:
            dev.connected = False
            raise ConnectionError("dropped before the select went out")
        return True

    monkeypatch.setattr(drv.asyncio, "sleep", nothing)
    monkeypatch.setattr(dev, "open", open_)
    monkeypatch.setattr(dev, "verbose", verbose)
    asyncio.run(dev.reopen())
    run.f.close()
    texts = [e[3] for e in run.events]
    assert len(opens) == 2
    assert any("Log level select failed" in t for t in texts)
    assert texts[-1] == "reconnected"


@pytest.mark.parametrize(
    ("tag", "line"),
    [
        ("B", "[E][fake_secplus2:69]: encode failed: cmd=081 not sent"),
        (
            "B",
            "[E][fake_secplus2:82]: TX failed: cmd=081 wrote 0 of 19 bytes, ESP_FAIL",
        ),
        ("B", "[W][fake_secplus2:130]: event queue full"),
        ("B", "[E][fake_secplus2:350]: model: OPEN plan dropped (event queue full)"),
        (
            "B",
            (
                "[E][fake_secplus2:496]: play: door nibble not 1-5 at offset 7 in "
                "'1500:3,900:7'; spec rejected, nothing scheduled"
            ),
        ),
        ("B", "[E][fake_secplus2:359]: model: play plan dropped (event queue full)"),
        ("B", "[W][fake_secplus2:207]: event 1 (a=2) held back 512 ms by a busy line"),
        ("A", "[E][obstfake:42]: could not start the 7 ms pulse (ESP_FAIL)"),
    ],
)
def test_a_fake_send_failure_makes_the_verdict_invalid(tag, line):
    events = [ev("A", OPEN_PRESS), ev(tag, line)]
    assert drv.fake_tx_lost(events)
    assert not drv.fake_tx_lost(events, 2)
    assert drv.checked_verdict(True, events, 0, True) == (
        None,
        " (the fake could not send or schedule a packet on time)",
    )


def test_fake_tx_lost_ignores_info_and_late_sends():
    events = [
        ev("A", "[I][obstfake:46]: pulsing D7 every 7 ms (beam clear)"),
        ev(
            "B",
            "[W][fake_secplus2:213]: event 1 (a=2) went out after 600 ms on a busy line",
        ),
        ev("B", "[I][fake_secplus2:86]: TX rc=1 cmd=081 nib=2 b1=40 b2=02"),
    ]
    assert not drv.fake_tx_lost(events)


def test_last_door_state_reads_only_from_the_restart_on():
    events = [ev("A", "[D][ratgdo:165]: Door state=OPEN")]
    assert drv.last_door_state(events, 0, "?") == "OPEN"
    # the restart's boot had no capture: the cover is the only witness, and at the closed end it
    # shows STOPPED the same as CLOSED
    assert drv.last_door_state(events, 1, "pos=0.000 op=IDLE") is None
    assert drv.last_door_state(events, 1, "pos=1.000 op=IDLE") == "OPEN"
    assert drv.last_door_state(events, 1, "pos=0.500 op=IDLE") is None
    events.append(ev("A", "[D][ratgdo:165]: Door state=STOPPED"))
    assert drv.last_door_state(events, 1, "pos=0.000 op=IDLE") == "STOPPED"


def test_a_dut_drop_moves_the_state_window(tmp_path, monkeypatch):
    run = new_run(tmp_path)

    async def no_reopen(*_args):
        return None

    monkeypatch.setattr(run.a, "reopen", no_reopen)
    run.ev("A", "LOG", "[D][ratgdo:165]: Door state=OPEN")
    # this script's own restart drop: the window moved at the press, the boot's states stay in it
    run.a.closing = True
    asyncio.run(run.a.on_stop(False))
    assert run.last_state() == "OPEN"
    run.a.closing = False
    asyncio.run(run.a.on_stop(False))
    assert run.state_since == 1
    assert run.last_state() is None
    run.a.st["cover:Door"] = "pos=1.000 op=IDLE"
    assert run.last_state() == "OPEN"
    # the fake's drops do not touch the DUT's window
    run.b.closing = True
    run.ev("A", "LOG", "[D][ratgdo:165]: Door state=STOPPED")
    asyncio.run(run.b.on_stop(False))
    assert run.last_state() == "STOPPED"
    run.f.close()


def test_a_proven_closed_stands_until_a_change_or_a_reconnect(tmp_path):
    """A door already CLOSED when the run connects logs no `Door state=`: c1 without calib failed on it."""
    run = new_run(tmp_path)
    run.ev("B", "LOG", "a report")
    assert run.last_state() is None
    run.closed_at = len(run.events)
    assert run.last_state() == "CLOSED"
    run.ev("A", "LOG", "[D][ratgdo:165]: Door state=STOPPED")
    assert run.last_state() == "STOPPED"
    run.state_since = len(run.events)
    assert run.last_state() is None
    run.f.close()


def test_closed_after_report():
    rx = ev(
        "A", "[D][ratgdo_secplus2:243]: cmd=081 (STATUS) byte2=02 byte1=40 nibble=2"
    )
    at_rest = "pos=0.000 op=IDLE"
    # a logged state wins
    stopped = [ev("A", "[D][ratgdo:165]: Door state=STOPPED"), rx]
    assert not drv.closed_after_report(stopped, 0, 1, at_rest, True)
    closed = [ev("A", "[D][ratgdo:165]: Door state=CLOSED")]
    assert drv.closed_after_report(closed, 0, 0, at_rest, True)
    # no change logged since the reconnect: the received report left it CLOSED
    assert drv.closed_after_report([rx], 0, 0, at_rest, True)
    assert not drv.closed_after_report([rx], 0, 0, at_rest, False)
    assert not drv.closed_after_report([rx], 0, 0, "pos=0.400 op=IDLE", True)
    dropped = [
        rx,
        ev("A", "[W][ratgdo:99]: Dropping protocol state CLOSED due to latched manual"),
    ]
    assert not drv.closed_after_report(dropped, 0, 0, at_rest, True)


def ensure_closed_run(tmp_path, monkeypatch, connected=True, seen=(), waits=None):
    run = new_run(tmp_path)

    async def nothing(*_args, **_kwargs):
        return None

    async def wait_connected(*_args, **_kwargs):
        return connected

    async def wait_for(tag, pat, timeout, since=None):
        if waits is not None:
            waits.append(pat)
        return any(re.search(pat, line) for line in seen)

    monkeypatch.setattr(drv.asyncio, "sleep", nothing)
    monkeypatch.setattr(run.a, "wait_connected", wait_connected)
    monkeypatch.setattr(run.b, "action", nothing)
    monkeypatch.setattr(run, "wait_for", wait_for)
    run.a.st["cover:Door"] = "pos=0.000 op=IDLE"
    return run


def test_ensure_closed_needs_the_dut_connected(tmp_path, monkeypatch, capsys):
    run = ensure_closed_run(tmp_path, monkeypatch, connected=False)
    assert not asyncio.run(run.ensure_closed())
    run.f.close()
    assert "ensure_closed: A not connected ok=False" in capsys.readouterr().out


def test_ensure_closed_needs_ratgdo_to_get_the_closed_report(
    tmp_path, monkeypatch, capsys
):
    # no closed end and a CLOSED-looking cover: the stale state alone is not enough
    run = ensure_closed_run(tmp_path, monkeypatch)
    assert not asyncio.run(run.ensure_closed())
    run.f.close()
    run = ensure_closed_run(
        tmp_path,
        monkeypatch,
        seen=["[D][ratgdo_secplus2:243]: cmd=081 (STATUS) byte2=02 byte1=40 nibble=2"],
    )
    assert asyncio.run(run.ensure_closed())
    run.f.close()
    # CLOSED from the encoder alone (manual-operation detection): the opener's CLOSED never came
    run = ensure_closed_run(
        tmp_path, monkeypatch, seen=["[D][ratgdo:165]: Door state=CLOSED"]
    )
    assert not asyncio.run(run.ensure_closed())
    run.f.close()
    assert "CLOSED received=False" in capsys.readouterr().out


def test_ensure_closed_waits_for_the_encoder_only_after_steps(tmp_path, monkeypatch):
    rx = "[D][ratgdo_secplus2:243]: cmd=081 (STATUS) byte2=02 byte1=40 nibble=2"
    waits = []
    run = ensure_closed_run(tmp_path, monkeypatch, seen=[rx], waits=waits)
    assert asyncio.run(run.ensure_closed())
    run.f.close()
    assert "Encoder stopped" not in waits

    waits = []
    run = ensure_closed_run(tmp_path, monkeypatch, seen=[rx], waits=waits)
    run.closed_end = 0
    run.a.st["sensor:Encoder"] = "3"

    async def steps(n, direction, period=150):
        run.a.st["sensor:Encoder"] = "0"

    monkeypatch.setattr(run, "steps", steps)
    # stepped back but never logged the stop
    assert not asyncio.run(run.ensure_closed())
    run.f.close()
    assert "Encoder stopped" in waits


def test_a_log_level_drop_mid_case_makes_the_verdict_invalid():
    verbose = ev("A", "sel:Log level Verbose", "ST")
    debug = ev("A", "sel:Log level Debug", "ST")
    # dropped out of Verbose and back while connected: presses may be missing
    events = [verbose, ev("H", "CASE c1", "MARK"), debug, ev("A", OPEN_PRESS), verbose]
    assert drv.checked_verdict(True, events, 1, True)[0] is None
    # a drop before the case is not this case's
    assert drv.checked_verdict(True, events, 4, True) == (True, "")


def test_a_boot_case_reboot_is_not_a_log_level_drop():
    events = [
        ev("A", "sel:Log level Verbose", "ST"),
        ev("H", "CASE boot3a restart", "MARK"),
        ev("A", "restarting, reconnecting", "API"),
        # the rebooted device's own state, before the driver sets Verbose again
        ev("A", "sel:Log level Debug", "ST"),
        ev("A", "sel:Log level Verbose", "ST"),
        ev("A", OPEN_PRESS),
        ev("B", FAKE_RX[OPEN_PRESS]),
        ev("B", FAKE_REL[OPEN_PRESS]),
    ]
    assert drv.checked_verdict(True, events, 1, True) == (True, "")
    # once Verbose is back, a later drop counts
    events.append(ev("A", "sel:Log level Info", "ST"))
    assert drv.checked_verdict(True, events, 1, True)[0] is None


def test_an_unsaved_boot_case_takes_no_count_off_the_end(tmp_path):
    run = new_run(tmp_path)
    with pytest.raises(drv.SetupError, match="only at an end"):
        asyncio.run(run.boot_case("c8a", off_steps=2, want_closed=True))
    run.f.close()


def test_a_failed_saved_boot_keeps_partial_cal(tmp_path, capsys, monkeypatch):
    run = new_run(tmp_path)
    run.closed_end, run.cal = 0, [0, 120]
    run.partial_cal = True  # an earlier boot1x

    async def nothing(*_args, **_kwargs):
        return None

    monkeypatch.setattr(drv.asyncio, "sleep", nothing)
    monkeypatch.setattr(run, "reset_closed", nothing)
    monkeypatch.setattr(run, "wait_for", nothing)
    monkeypatch.setattr(run.a, "action", nothing)  # set_saved_encoder never confirms
    monkeypatch.setattr(run.b, "action", nothing)
    args = drv.boot_case_args("boot3a")
    asyncio.run(run.guarded("boot3a", lambda: run.boot_case("boot3a", **args)))
    run.f.close()
    assert "VERDICT boot3a: INVALID" in capsys.readouterr().out
    run.load()
    assert run.partial_cal


@pytest.mark.parametrize(
    ("st", "ok"),
    [
        ({"switch:Beam clear": "True", "bin:Obstruction": "False"}, True),
        ({"switch:Beam clear": "False", "bin:Obstruction": "False"}, False),
        ({"switch:Beam clear": "True", "bin:Obstruction": "True"}, False),
        ({"bin:Obstruction": "False"}, False),
    ],
)
def test_beam_problem_needs_the_switch_on_and_the_sensor_clear(st, ok):
    assert (drv.beam_problem(st) is None) == ok


def test_a_skipped_recalibration_drops_the_learned_ends(tmp_path, capsys, monkeypatch):
    run = new_run(tmp_path)
    run.closed_end, run.cal = 0, [0, 120]

    async def nothing(*_args, **_kwargs):
        return None

    async def a80_with_retry(name, label, reset):
        m = run.mark(f"CASE {name}")
        run.ev("A", "LOG", RX_STOPPED)
        run.ev("A", "LOG", "[I][ratgdo:1]: Auto-calibrated encoder direction")
        return m

    async def seen(*_args, **_kwargs):
        return True

    async def not_closed():
        return False

    monkeypatch.setattr(drv.asyncio, "sleep", nothing)
    monkeypatch.setattr(run, "a80_with_retry", a80_with_retry)
    monkeypatch.setattr(run, "wait_for", seen)
    monkeypatch.setattr(run, "ensure_closed", not_closed)
    monkeypatch.setattr(run.a, "cover", nothing)
    monkeypatch.setattr(run.b, "action", nothing)
    asyncio.run(run.a80_case("c1", 0, True))
    run.f.close()
    assert "not recalibrated" in capsys.readouterr().out
    assert (run.closed_end, run.cal) == (None, None)
    run.load()
    assert run.closed_end is None


@pytest.mark.parametrize("fails_at", ["close", "restore", "recalibrate"])
def test_a_flip_drops_the_ends_before_anything_can_raise(
    tmp_path, capsys, monkeypatch, fails_at
):
    run = new_run(tmp_path)
    run.closed_end, run.cal = 0, [0, 120]
    run.save()
    notes = []

    async def nothing(*_args, **_kwargs):
        return None

    async def a80_with_retry(name, label, reset):
        m = run.mark(f"CASE {name}")
        run.ev("A", "LOG", RX_STOPPED)
        run.ev("A", "LOG", "[I][ratgdo:1]: Auto-calibrated encoder direction")
        return m

    async def seen(*_args, **_kwargs):
        return True

    async def cover(verb):
        if fails_at == "close":
            raise drv.SetupError("A not connected for cover close")

    async def b_action(name, **values):
        # only the restores in the finally fail
        if fails_at == "restore" and values in ({"ms": 1000}, {"enabled": True}):
            raise drv.APIConnectionError("Connection is closed")

    async def ensure_closed():
        # the recalibration starts with the old ends already gone
        notes.append(run.closed_end)
        return fails_at != "recalibrate"

    async def calib(_reverse=False):
        notes.append("calib")

    monkeypatch.setattr(drv.asyncio, "sleep", nothing)
    monkeypatch.setattr(run, "a80_with_retry", a80_with_retry)
    monkeypatch.setattr(run, "wait_for", seen)
    monkeypatch.setattr(run, "ensure_closed", ensure_closed)
    monkeypatch.setattr(run, "calib", calib)
    monkeypatch.setattr(run, "lost_steps", lambda *_args: "")
    monkeypatch.setattr(run, "steps", nothing)
    monkeypatch.setattr(run.a, "cover", cover)
    monkeypatch.setattr(run.b, "action", b_action)
    asyncio.run(run.guarded("c3", lambda: run.a80_case("c3", 3, False)))
    run.f.close()
    out = capsys.readouterr().out
    assert (run.closed_end, run.cal) == (None, None)
    run.load()
    assert run.closed_end is None
    if fails_at == "close":
        # the case's own error, not a restore's, is what the verdict names
        assert "setup failed after the verdict (A not connected for cover close)" in out
        assert notes == []
    elif fails_at == "restore":
        assert "restoring the fake's set_react_ms" in out
        assert "restoring the fake's set_auto" in out
        assert notes == [None, "calib"]
    else:
        assert notes == [None]


def test_a_failed_restore_keeps_the_original_error(tmp_path, capsys, monkeypatch):
    run = new_run(tmp_path)

    async def nothing(*_args, **_kwargs):
        return None

    async def b_action(name, **values):
        if name == "set_auto" and values["enabled"]:
            raise drv.SetupError("B not connected for action set_auto")

    async def open_fails(verb):
        raise drv.APIConnectionError("Connection is closed")

    monkeypatch.setattr(drv.asyncio, "sleep", nothing)
    monkeypatch.setattr(run, "reset_closed", nothing)
    monkeypatch.setattr(run.a, "wait_connected", nothing)
    monkeypatch.setattr(run.b, "wait_connected", nothing)
    monkeypatch.setattr(run.a, "cover", open_fails)
    monkeypatch.setattr(run.b, "action", b_action)
    asyncio.run(run.guarded("m1", run.m1))
    run.f.close()
    out = capsys.readouterr().out
    assert (
        "restoring the fake's set_auto {'enabled': True} failed: B not connected" in out
    )
    assert "VERDICT m1: INVALID" in out
    assert "(Connection is closed)" in out


@pytest.mark.parametrize(
    ("name", "values", "ok"),
    [
        ("set_early_stop_reply", {"door": 2}, True),
        ("set_early_stop_reply", {"door": 3}, True),
        ("set_early_stop_reply", {"door": 1}, False),
        ("set_travel_ms", {"ms": 0}, True),
        ("set_travel_ms", {"ms": 600000}, True),
        ("set_travel_ms", {"ms": 600001}, False),
        ("set_react_ms", {"ms": -1}, False),
        ("set_status_reply_ms", {"ms": 150}, True),
        ("set_status_reply_ms", {"ms": 1.5}, False),
        ("set_auto", {"enabled": True}, True),
    ],
)
def test_fake_setters_take_only_their_range(name, values, ok):
    assert (drv.bad_fake_value(name, values) is None) == ok


def test_the_fake_s_rejected_setter_makes_the_case_invalid():
    for line in (
        "[E][fake_secplus2:30]: set_react_ms: -5 rejected",
        "[E][fake_secplus2:38]: set_early_stop_reply: 4 rejected",
        "[E][fake_secplus2:445]: report: door 9 rejected (1-5)",
    ):
        assert drv.fake_tx_lost([ev("B", line)])
    assert not drv.fake_tx_lost(
        [ev("B", "[I][fake_secplus2:1]: STATUS door=OPEN sent")]
    )


def test_reopen_gives_up_at_the_deadline_on_repeated_drops(tmp_path, monkeypatch):
    run = new_run(tmp_path)
    dev = run.a
    opens = []

    async def nothing(*_args, **_kwargs):
        return None

    async def open_(timeout=60):
        opens.append(timeout)
        dev.connected = True

    async def verbose(timeout=5):
        dev.connected = False  # drops again every time
        return True

    monkeypatch.setattr(drv.asyncio, "sleep", nothing)
    monkeypatch.setattr(dev, "open", open_)
    monkeypatch.setattr(dev, "verbose", verbose)
    asyncio.run(dev.reopen(timeout=0))
    run.f.close()
    assert len(opens) == 1
    assert "gave up reconnecting" in run.events[-1][3]


def test_c6_view_keeps_its_subcases_across_the_resets(tmp_path, capsys, monkeypatch):
    run = new_run(tmp_path)
    run.closed_end, run.closed_dir, run.cal = 120, -1, [0, 120]

    async def a80_case(name, *_args):
        run.mark("ensure_closed: state=CLOSED enc=120 ok=True")
        m = run.mark(f"CASE {name} up=1 try=0")
        run.verdict(name, m, True)

    monkeypatch.setattr(run, "a80_case", a80_case)
    asyncio.run(run.run_case("c6"))
    run.mark("ensure_closed: state=CLOSED")
    run.mark("CASE c1 up=0 after=0 closed_dir=-1 try=0")
    run.f.close()
    lines = (tmp_path / "run.txt").read_text().splitlines()
    out = drv.case_timeline(lines, "c6")
    assert out[0].endswith("== CASE c6")
    assert [
        line.split("== ")[1].split(":")[0] for line in out if "VERDICT" in line
    ] == [
        "VERDICT c6-2",
        "VERDICT c6-4",
        "VERDICT c6-3",
    ]
    assert not any("c1" in line for line in out)


def test_setup_checks_start_before_the_a80(tmp_path, capsys):
    run = new_run(tmp_path)
    m0 = run.mark("CASE c7 setup")
    run.ev("B", "API", "connection lost, reconnecting")
    m = run.mark("CASE c7 A80 after the settling steps")
    run.verdict("c7", m, True, checks_since=m0)
    run.verdict("c7x", m, True)
    run.f.close()
    out = capsys.readouterr().out
    assert "VERDICT c7: INVALID" in out
    assert "VERDICT c7x: PASS" in out


def test_boot_lines_keep_their_place_in_time(tmp_path, monkeypatch):
    run = new_run(tmp_path)
    run.args.capture, run.args.serial_port = "serial_capture.py", "/dev/null"
    real_sleep = asyncio.sleep

    class Proc:
        def __init__(self, argv):
            self.cap = argv[4]
            self.returncode = None

        def poll(self):
            return self.returncode

    procs = []

    def popen(argv):
        procs.append(Proc(argv))
        return procs[-1]

    async def restart():
        Path(procs[0].cap).write_text(
            "[10:00:00][D][ratgdo:165]: Door state=STOPPED\n[10:00:00]part",
            encoding="utf-8",
        )
        await real_sleep(0.05)
        run.ev("A", "API", "reconnected")
        with Path(procs[0].cap).open("a", encoding="utf-8") as f:
            f.write("ial Encoder line\n")
        procs[0].returncode = 0

    async def short_sleep(_seconds):
        await real_sleep(0.001)

    monkeypatch.setattr(drv.subprocess, "Popen", popen)
    monkeypatch.setattr(run.a, "restart", restart)
    monkeypatch.setattr(drv.asyncio, "sleep", short_sleep)
    code, lines = asyncio.run(run.capture_boot("c8a"))
    run.f.close()
    assert code == 0
    assert len(lines) == 2
    texts = [e[3] for e in run.events]
    assert texts == [
        "[10:00:00][D][ratgdo:165]: Door state=STOPPED",
        "reconnected",
        "[10:00:00]partial Encoder line",
        "capture ended",
    ]


BOOT_LOG = [
    "[I][logger:049]: Log initialized",
    "[D][ratgdo:063]: Door state=CLOSED",
]


@pytest.mark.parametrize(
    ("port", "capture", "verdicts"),
    [
        (None, True, []),
        (None, False, ["INVALID"]),
        ("/dev/null", (0, BOOT_LOG), []),
        ("/dev/null", (1, BOOT_LOG), ["INVALID"]),
        ("/dev/null", (0, BOOT_LOG[1:]), ["INVALID"]),
        ("/dev/null", (0, BOOT_LOG * 2), ["INVALID"]),
        ("/dev/null", (0, []), ["INVALID"]),
    ],
)
def test_the_restart_case_records_its_boot(
    tmp_path, monkeypatch, port, capture, verdicts
):
    """lost_replies.py cannot judge a boot with no serial log."""
    run = new_run(tmp_path)
    run.args.capture, run.args.serial_port = "serial_capture.py", port
    calls = []

    async def capture_boot(name):
        calls.append(f"capture {name}")
        return capture

    async def restart():
        calls.append("restart")
        return capture

    async def sleep(seconds):
        calls.append(seconds)

    monkeypatch.setattr(run, "capture_boot", capture_boot)
    monkeypatch.setattr(run.a, "restart", restart)
    monkeypatch.setattr(drv.asyncio, "sleep", sleep)
    asyncio.run(run.run_case("restart"))
    run.f.close()
    waited = [40] if capture is True else []
    assert calls == (["capture restart"] if port else ["restart", *waited])
    assert [word for _, word in run.verdicts] == verdicts


@pytest.mark.parametrize("flag", ["--serial-port", "--capture"])
def test_the_serial_flags_only_work_as_a_pair(monkeypatch, capsys, flag):
    argv = ["secplus2_encoder.py", "run", "dut", "fake", "out", "restart", flag, "x"]
    monkeypatch.setattr(drv.sys, "argv", argv)
    with pytest.raises(SystemExit) as err:
        drv.main()
    assert err.value.code == 2
    assert "go together" in capsys.readouterr().err


@pytest.mark.parametrize(
    "case",
    [
        # the collapsed try sent nothing and the STOPPED left ratgdo as the boot did
        ((), "CLOSED", "PASS"),
        # a Close alone went out: the door moved
        ((CLOSE_PRESS,), "CLOSED", "INVALID"),
        # back from the STOPPED, ratgdo no longer shows the boot's CLOSED
        ((), "STOPPED", "INVALID"),
    ],
)
def test_a_boot_a80_retry_needs_the_boot_state_back(
    tmp_path, capsys, monkeypatch, case
):
    sent_first, state, verdict = case
    run = new_run(tmp_path)
    tries = []

    async def nothing(*_args, **_kwargs):
        return None

    async def a80():
        tries.append(1)
        if len(tries) == 1:
            for line in sent_first:
                sent(run, line)
            return False
        sent(run, OPEN_PRESS)
        sent(run, STOP_PRESS)
        run.ev("A", "LOG", RX_STOPPED)
        return True

    async def fake_action(name, **values):
        if name == "report" and values.get("door") == drv.STOPPED:
            run.ev("A", "LOG", RX_STOPPED)
            run.ev("A", "LOG", f"[D][ratgdo:165]: Door state={state}")

    async def logged(tag, pat, _timeout, since=None):
        return run.has(since or 0, tag, pat)

    run.ev("A", "SERIAL", "[D][ratgdo:165]: Door state=CLOSED")
    monkeypatch.setattr(drv.asyncio, "sleep", nothing)
    monkeypatch.setattr(run, "a80", a80)
    monkeypatch.setattr(run, "wait_for", logged)
    monkeypatch.setattr(run.b, "action", fake_action)
    asyncio.run(run.guarded("boot3a-a80", lambda: run.boot_a80("boot3a", True)))
    run.f.close()
    out = capsys.readouterr().out
    assert f"VERDICT boot3a-a80: {verdict}" in out
    if verdict == "INVALID":
        assert len(tries) == 1


def test_a_setup_failure_before_the_case_mark_still_marks_the_case(tmp_path, capsys):
    run = new_run(tmp_path)
    # an older c1 run in OUT, then c1 on a fresh bench: reset_closed fails before any CASE mark
    run.verdict("c1", run.mark("CASE c1 up=0 after=0 closed_dir=1 try=0"), True)
    run.load()
    asyncio.run(run.guarded("c1", lambda: run.a80_case("c1", 0, True)))
    run.f.close()
    out = capsys.readouterr().out
    assert "CASE c1 setup failed" in out
    lines = (tmp_path / "run.txt").read_text().splitlines()
    last = drv.case_timeline(lines, "c1", last=True)
    assert last[0].endswith("== CASE c1 setup failed")
    assert any("VERDICT c1: INVALID" in line for line in last)
    assert not any("VERDICT c1: PASS" in line for line in last)


def recording_run(tmp_path, monkeypatch):
    """A run whose fake actions are recorded and whose waits pass at once."""
    run = new_run(tmp_path)
    run.closed_end, run.closed_dir, run.cal = 0, 1, [0, 120]
    calls = []

    async def action(name, **kw):
        calls.append((name, kw))

    async def nothing(*_args, **_kwargs):
        return None

    async def yes(*_args, **_kwargs):
        return True

    monkeypatch.setattr(drv.asyncio, "sleep", nothing)
    monkeypatch.setattr(run.b, "action", action)
    monkeypatch.setattr(run.a, "action", nothing)
    monkeypatch.setattr(run.a, "cover", nothing)
    monkeypatch.setattr(run, "steps", nothing)
    monkeypatch.setattr(run, "wait_for", yes)
    return run, calls


def test_a80_cases_put_react_ms_back_when_they_end_early(tmp_path, monkeypatch):
    run, calls = recording_run(tmp_path, monkeypatch)

    async def a80_with_retry(name, label, reset):
        await reset(0)
        return run.mark(f"CASE {name}")

    def boom(*_args):
        raise drv.SetupError("A not connected")

    async def nothing():
        return None

    run.a.st["sensor:Encoder"] = "0"
    monkeypatch.setattr(run, "last_state", lambda *_args: "CLOSED")
    monkeypatch.setattr(run, "reset_closed", nothing)

    monkeypatch.setattr(run, "a80_with_retry", a80_with_retry)
    monkeypatch.setattr(run, "lost_steps", boom)
    asyncio.run(run.guarded("c1", lambda: run.a80_case("c1", 0, True)))
    assert calls[-2:] == [
        ("set_react_ms", {"ms": 1000}),
        ("set_auto", {"enabled": True}),
    ]
    calls.clear()
    monkeypatch.setattr(run.a, "cover", boom)
    asyncio.run(
        run.guarded(
            "c5a-up3-before",
            lambda: run.uncalibrated_a80("c5a-up3-before", 3, 0, nothing),
        )
    )
    run.f.close()
    assert ("set_react_ms", {"ms": 3000}) in calls
    assert calls[-1] == ("set_react_ms", {"ms": 1000})


def test_a80_close_m1_and_one_end_put_auto_back_on_error(tmp_path, monkeypatch):
    run, calls = recording_run(tmp_path, monkeypatch)

    async def nothing(*_args, **_kwargs):
        return None

    async def fails(*_args, **_kwargs):
        raise drv.SetupError("A not connected")

    async def a80_with_retry(name, label, reset):
        return run.mark(f"CASE {name}")

    async def close_fails(verb):
        if verb == "close":
            raise drv.SetupError("A not connected for cover close")

    monkeypatch.setattr(run, "reset_closed", nothing)
    monkeypatch.setattr(run, "calibration_reset", nothing)
    monkeypatch.setattr(run, "lost_steps", lambda *_args: "")
    monkeypatch.setattr(run, "a80_with_retry", a80_with_retry)
    # c3's HA Close after the verdict turns auto off, then the send fails
    monkeypatch.setattr(run.a, "cover", close_fails)
    asyncio.run(run.guarded("c3", lambda: run.a80_case("c3", 3, False)))
    assert ("set_auto", {"enabled": False}) in calls
    assert calls[-1] == ("set_auto", {"enabled": True})
    calls.clear()
    monkeypatch.setattr(run.a, "cover", fails)
    asyncio.run(run.guarded("m1", run.m1))
    assert calls[-1] == ("set_auto", {"enabled": True})
    calls.clear()
    monkeypatch.setattr(run.a, "button", fails)
    asyncio.run(run.guarded("c5b", run.one_end))
    run.f.close()
    assert ("set_auto", {"enabled": False}) in calls
    assert calls[-1] == ("set_auto", {"enabled": True})


def test_close_cancels_a_pending_reopen(tmp_path):
    run = new_run(tmp_path)

    async def main():
        run.b.c = FakeClient(run.b)
        run.b.reopening = asyncio.get_running_loop().create_task(asyncio.sleep(60))
        await run.b.close()
        return run.b.reopening

    task = asyncio.run(main())
    run.f.close()
    assert task.cancelled()


@pytest.mark.parametrize("door", [0, 6, -1, None])
def test_report_and_set_door_reject_doors_outside_1_to_5(tmp_path, door):
    run = new_run(tmp_path)
    for name in ("report", "set_door"):
        with pytest.raises(ValueError, match="not 1-5"):
            asyncio.run(run.b.action(name, door=door))
    run.f.close()
    # the fake's own rejection makes the case INVALID
    assert drv.fake_tx_lost(
        [ev("B", "[E][fake_secplus2:445]: report: door 9 rejected (1-5)")]
    )


def test_early_closed_puts_auto_back_on_every_exit(tmp_path, monkeypatch, capsys):
    run, calls = recording_run(tmp_path, monkeypatch)

    async def nothing(*_args, **_kwargs):
        return None

    async def reached(_want, _timeout=8):
        return True

    monkeypatch.setattr(run, "reset_closed", nothing)
    monkeypatch.setattr(run, "wait_settled", nothing)
    monkeypatch.setattr(run, "wait_enc", reached)
    # no count at the open end
    asyncio.run(run.early_closed("c7", 1, (300,), True))
    run.f.close()
    assert "no encoder count at the open end" in capsys.readouterr().out
    assert calls[-1] == ("set_auto", {"enabled": True})


@pytest.mark.parametrize(
    ("case", "word"),
    [((True, True), "PASS"), ((False, True), "INVALID"), ((True, False), "INVALID")],
)
def test_the_closed_case_gives_a_verdict(tmp_path, capsys, monkeypatch, case, word):
    ok, learned = case
    run = new_run(tmp_path)
    if learned:
        run.closed_end, run.cal = 0, [0, 120]

    async def ensure_closed():
        return ok

    monkeypatch.setattr(run, "ensure_closed", ensure_closed)
    asyncio.run(run.run_case("closed"))
    run.f.close()
    out = capsys.readouterr().out
    assert f"VERDICT closed: {word}" in out
    # no closed end: the count was never checked
    assert ("count unchecked" in out) == (not learned)
    lines = (tmp_path / "run.txt").read_text().splitlines()
    assert any("VERDICT closed" in line for line in drv.case_timeline(lines, "closed"))


@pytest.mark.parametrize(
    ("name", "verdicts"), [("c1", [("c1", "INVALID")]), ("query", [])]
)
def test_a_case_without_a_verdict_is_invalid(tmp_path, name, verdicts):
    run = new_run(tmp_path)

    async def silent():
        return None

    asyncio.run(run.guarded(name, silent))
    run.f.close()
    assert run.verdicts == verdicts


def run_verdicts(tmp_path, monkeypatch, cases, ends=None, query=None):
    """run_list() over cases that give the verdict they name; "drop" raises, "group" gives two, helpers none, but
    "query" makes the fake log `query`. ends: what the fake logs before CASE OVER as it ends case number N, None when
    it cannot be reached, "" when CASE OVER does not come. Returns (exit code, log)."""
    run = new_run(tmp_path)
    ended = iter(range(len(cases)))

    async def run_case(case):
        if case == "drop":
            raise OSError("the network went away")
        for name in {"group": ["g1", "g2"]}.get(case, [case]):
            if not drv.HELPER.fullmatch(name):
                ok = {"fail": False, "invalid": None}.get(name, True)
                run.verdict(name, run.mark(f"CASE {name}"), ok)
        if case == "query" and query:
            run.ev("B", "LOG", query)

    async def action(name, **_values):
        assert name == "cancel_plan"
        line = (ends or {}).get(next(ended), "ended")
        if line is None:
            raise drv.SetupError("not connected")
        if line:
            run.ev("B", "LOG", line)
            run.ev("B", "LOG", "[I][fake_secplus2:310]: CASE OVER")

    async def no_sleep(seconds):
        return None

    monkeypatch.setattr(run, "run_case", run_case)
    monkeypatch.setattr(run.b, "action", action)
    monkeypatch.setattr(drv.asyncio, "sleep", no_sleep)
    monkeypatch.setattr(drv, "CASE_END_WAIT", 0.01)
    code = 0
    try:
        with drv.end_line(run.mark):
            passed = asyncio.run(drv.run_list(run, cases))
        run.mark(f"END {passed} verdicts, all PASS")
    except SystemExit as err:
        code = err.code
    except OSError:
        code = 1
    run.f.close()
    return code, (tmp_path / "run.txt").read_text()


@pytest.mark.parametrize(
    ("cases", "code", "end"),
    [
        (["pass", "pass"], 0, "END 2 verdicts, all PASS"),
        (["pass", "fail"], 1, "END FAIL: fail=FAIL"),
        (["invalid", "fail"], 1, "END FAIL: invalid=INVALID fail=FAIL"),
        (["invalid", "pass"], 1, "END incomplete: invalid=INVALID"),
        (["pass", "restart", "sleep5"], 0, "END 1 verdicts, all PASS"),
        (["query"], 1, "END incomplete: no case gave a verdict"),
        (["pass", "drop", "pass"], 1, "END incomplete: cut off by OSError"),
    ],
)
def test_the_exit_code_follows_the_verdicts(tmp_path, monkeypatch, cases, code, end):
    got, text = run_verdicts(tmp_path, monkeypatch, cases)
    assert got == code
    assert end in text.splitlines()[-1]
    assert ("never finished: drop pass" in text) == ("drop" in cases)


def test_a_run_cut_off_while_closing_does_not_end_as_a_pass(tmp_path, monkeypatch):
    async def run_cases(_run, _args):
        return 1

    async def close_fails(_dev):
        raise OSError("cut off")

    monkeypatch.setattr(drv, "run_cases", run_cases)
    monkeypatch.setattr(drv.Dev, "close", close_fails)
    args = argparse.Namespace(
        out=str(tmp_path / "run.txt"), dut="dut", fake="fake", key=None, fake_key=None
    )
    with pytest.raises(OSError, match="cut off"):
        asyncio.run(drv.run(args))
    ends = [x for x in (tmp_path / "run.txt").read_text().splitlines() if " END " in x]
    assert len(ends) == 1 and "END incomplete" in ends[0]


VOID = "[W][fake_secplus2:292]: VOID: 1 presses to ignore never came"


@pytest.mark.parametrize("ends", [{1: VOID}, {1: None}, {1: ""}])
def test_a_press_that_never_came_spoils_its_own_case(tmp_path, monkeypatch, ends):
    """The fake says it only when the case is ended, so every case is; also when the fake cannot be reached
    or does not answer."""
    cases = ["pass", "fail", "pass"]
    code, text = run_verdicts(tmp_path, monkeypatch, cases, ends)
    assert code == 1 and text.endswith("END incomplete: fail=INVALID\n")
    assert text.index("VERDICT fail: INVALID") < text.rindex("CASE pass")


@pytest.mark.parametrize(
    ("line", "word"),
    [
        ("[W][fake_secplus2:1]: UNPAIRED: DOOR OPEN press rc=7 never released", "FAIL"),
        ("[W][fake_secplus2:1]: RX decode failed pulse=1300", "INVALID"),
    ],
)
def test_what_comes_in_after_the_verdict_counts_as_before_it(
    tmp_path, monkeypatch, line, word
):
    """Only for the last verdict of a group: the checks of the one before it had ended."""
    code, text = run_verdicts(tmp_path, monkeypatch, ["group", "pass"], {0: line})
    assert code == 1 and f"VERDICT g2: {word} after its verdict (" in text
    assert text.splitlines()[-1].endswith(f": g2={word}")


def test_the_checks_after_the_case_leave_its_set_up_out(tmp_path, monkeypatch):
    """A set-up may restart the board; the verdict's own checks start after it."""
    run = new_run(tmp_path)
    run.ev("A", "API", "connection lost, reconnecting")
    run.verdict("c1", run.mark("CASE c1"), True)

    async def answers(_name):
        run.ev("B", "LOG", "CASE OVER")

    monkeypatch.setattr(run.b, "action", answers)
    assert asyncio.run(run.end_case(0, 0)) is None
    assert run.verdicts == [("c1", "PASS")]


def test_a_void_line_at_the_end_spoils_every_verdict_of_a_group(tmp_path, monkeypatch):
    code, text = run_verdicts(tmp_path, monkeypatch, ["pass", "group"], {1: VOID})
    assert code == 1
    assert "END incomplete: g1=INVALID g2=INVALID" in text.splitlines()[-1]


def test_a_void_line_of_a_helper_spoils_the_case_after_it(tmp_path, monkeypatch):
    cases = ["pass", "query", "pass"]
    code, text = run_verdicts(tmp_path, monkeypatch, cases, query=VOID)
    assert code == 1
    assert text.count("VERDICT pass: INVALID") == 1
    assert text.rindex("VERDICT pass: INVALID") > text.rindex("VERDICT pass: PASS")


@pytest.mark.parametrize("kw", [{"query": VOID}, {"ends": {1: VOID}}])
def test_a_void_line_of_the_last_helper_makes_the_run_incomplete(
    tmp_path, monkeypatch, kw
):
    code, text = run_verdicts(tmp_path, monkeypatch, ["pass", "query"], **kw)
    assert code == 1 and "END incomplete: query=INVALID" in text.splitlines()[-1]


def test_a_void_line_that_arrives_late_belongs_to_the_case_that_is_ended(
    tmp_path, monkeypatch
):
    """The script waits for the fake's CASE OVER, not for a fixed time."""
    run = new_run(tmp_path)

    async def answers_later(_name):
        def lines():
            run.ev("B", "LOG", VOID)
            run.ev("B", "LOG", "CASE OVER")

        asyncio.get_running_loop().call_later(0.05, lines)

    monkeypatch.setattr(run.b, "action", answers_later)
    run.verdict("c1", 0, True)
    assert "VOID" in asyncio.run(run.end_case(0, 0))
    assert run.verdicts == [("c1", "INVALID")]


def test_a_case_that_is_invalid_is_not_marked_again(tmp_path, monkeypatch):
    _, text = run_verdicts(tmp_path, monkeypatch, ["invalid"], {0: VOID})
    assert text.count("VERDICT invalid: INVALID") == 1
