"""Tests for the hardware-test skill's capture_diff.py."""

import capture_diff as cd  # the path comes from conftest.py
import pytest

RUN = """\
[21:22:16][C][wifi:754]: Starting
[21:22:16.120][D][ratgdo:510]: Door state=CLOSED
[21:22:17][I][fk:051]: [320] PRESS end, length 497 ms
[21:22:19][W][component:291]: wifi took a long time for an operation (86 ms), max is 50 ms
[21:22:20][I][fk:060]: [3320] ROWS DONE
"""


@pytest.fixture
def diff(monkeypatch, tmp_path, capsys):
    """Runs main() on two captures: its exit code and output."""

    def _diff(a, b, *options, end="ROWS DONE"):
        paths = []
        for name, text in (("a", a), ("b", b)):
            (tmp_path / name).write_text(text)
            paths.append(str(tmp_path / name))
        monkeypatch.setattr(
            "sys.argv", ["capture_diff.py", *paths, "--end", end, *options]
        )
        with pytest.raises(SystemExit) as stop:
            cd.main()
        out = capsys.readouterr()
        return stop.value.code, out.out + out.err

    return _diff


def test_clocks_line_numbers_and_wifi_do_not_count(diff):
    other = (
        RUN.replace("21:22", "09:01")
        .replace("510]", "523]")
        .replace("[320]", "[355]")
        .replace("497 ms", "503 ms")
        .replace("86 ms", "77 ms")
    )
    assert diff(RUN, other)[0] == 0


@pytest.mark.parametrize(
    ("old", "new"),
    [("Door state=CLOSED", "Door state=OPEN"), ("497 ms", "997 ms")],
)
def test_a_state_or_a_press_length_counts(diff, old, new):
    code, out = diff(RUN, RUN.replace(old, new))
    assert code == 1
    assert old in out and new in out


def test_two_captures_cut_off_at_the_same_line_do_not_pass(diff):
    cut = RUN[: RUN.index("[21:22:20]")]
    code, out = diff(cut, cut)
    assert code == 2
    assert "cut off" in out


def test_a_capture_with_no_matching_line_is_an_error(diff):
    code, out = diff("ROWS DONE\n", RUN)
    assert code == 2
    assert "--only" in out


def test_the_end_marker_is_required(monkeypatch):
    monkeypatch.setattr("sys.argv", ["capture_diff.py", "a", "b"])
    with pytest.raises(SystemExit) as stop:
        cd.main()
    assert stop.value.code == 2


def test_mask_blanks_an_estimate(diff):
    a = RUN + "[21:22:21][I][fk:1]: SNAP pos=0.51 op=0\n"
    assert diff(a, a.replace("0.51", "0.53"))[0] == 1
    assert diff(a, a.replace("0.51", "0.53"), "--mask", "pos=[0-9.]+")[0] == 0


def test_an_earlier_run_in_the_file_does_not_finish_the_last_one(diff):
    first = "09:00:00.000 RUN START\n" + RUN
    cut = first + "09:05:00.000 RUN START\n" + RUN[: RUN.index("[21:22:20]")]
    assert diff(cut, cut)[0] == 2
    assert diff(first.replace("=CLOSED", "=OPEN") + first, RUN)[0] == 0


def test_the_preamble_length_does_not_count(diff):
    failed = "[21:22:18][W][fake_secplus2:379]: RX decode failed pulse=1300\n"
    code, _ = diff(failed + RUN, failed.replace("1300", "1312") + RUN)
    assert code == 0


def test_unix_timestamps_do_not_count(diff):
    a = "1766397600.123 A LOG [D][ratgdo:060]: Door state=OPEN\n1766397601.123 H MARK END\n"
    assert diff(a, a.replace("17663976", "17663999"), end="END")[0] == 0


@pytest.mark.parametrize("word", ["FAIL", "incomplete"])
def test_a_run_that_did_not_pass_is_refused(diff, word):
    a = f"{RUN}09:00:00.000 END {word}: c1\n"
    code, out = diff(a, a, end="END")
    assert code == 2
    assert "did not pass" in out


def test_a_serial_record_s_own_clock_does_not_count(diff):
    a = "1766397600.123 A SERIAL [00:26:01.123][D][ratgdo:060]: Door state=OPEN\n1766397601.123 H MARK END\n"
    assert diff(a, a.replace("00:26:01.123", "00:31:07.456"), end="END")[0] == 0


ROWS = """\
[I][fk:1]: [100] ===== START
[I][fk:1]: [101] ===== Z1 beam break
[I][fk:1]: [120] BEAM steady16 -> blocked (mode 1 period 0 us)
[D][ratgdo:1]: Obstruction state=OBSTRUCTED
[I][fk:1]: [200] ===== Z2 busy line
[W][ratgdo:1]: Line busy for 10s, GDO connected? Dropping queued commands
[I][fk:1]: [300] ===== DONE
"""


def without(word: str) -> str:
    return "".join(x for x in ROWS.splitlines(True) if word not in x)


def test_a_row_that_is_empty_on_both_sides_is_void(diff):
    assert diff(ROWS, ROWS, end="DONE")[0] == 0
    empty = without("Line busy")
    code, out = diff(empty, empty, end="DONE")
    assert code == 2 and "Z2 busy line' is void" in out


def test_a_row_needs_the_proof_of_its_stimulus(diff):
    proofs = ("--proof", "beam=BEAM .*blocked", "--proof", "busy=Line busy for 10s")
    assert diff(ROWS, ROWS, *proofs, end="DONE")[0] == 0
    lost = without("BEAM")
    assert diff(lost, lost, end="DONE")[0] == 0
    code, out = diff(lost, lost, *proofs, end="DONE")
    assert code == 2 and "Z1 beam break' is void" in out


def test_a_quiet_row_passes_with_its_proof(diff):
    quiet = without("Obstruction")
    assert diff(quiet, quiet, end="DONE")[0] == 2
    assert diff(quiet, quiet, "--proof", "beam=BEAM .*blocked", end="DONE")[0] == 0


def test_only_quiet_rows_pass_with_their_proofs(diff):
    """A row of a stimulus that must change nothing: no line of the firmware at all."""
    quiet = "[I][fk:1]: ===== beam\n[I][fk:1]: BEAM steady -> blocked\n[I][fk:1]: ===== DONE\n"
    assert diff(quiet, quiet, "--proof", "beam=BEAM .*blocked", end="DONE")[0] == 0
    assert diff(quiet, quiet, "--proof", "beam=BEAM .*clear", end="DONE")[0] == 2


def test_a_line_that_moved_to_another_row_differs(diff):
    state = "[D][ratgdo:1]: Door state=OPEN\n"
    proofs = ("--proof", "Z=BEAM|busy")
    a = ROWS.replace("[I][fk:1]: [200] =====", f"{state}[I][fk:1]: [200] =====")
    b = ROWS.replace("[W][ratgdo:1]: Line", f"{state}[W][ratgdo:1]: Line")
    code, out = diff(a, b, *proofs, end="DONE")
    assert code == 1
    assert "[Z1 beam break #1] " in out and "[Z2 busy line #1] " in out


def test_a_line_that_moved_to_the_next_row_of_the_same_name_differs(diff):
    row = "[I][fk:1]: ===== Z1\n[D][ratgdo:1]: Door state={}\n"
    state = "[D][ratgdo:1]: Door state=STOPPED\n"
    first, last = row.format("OPEN"), row.format("OPEN") + "DONE\n"
    assert diff(first + state + last, first + state + last, end="DONE")[0] == 0
    b = first + last.replace("DONE\n", state + "DONE\n")
    code, out = diff(first + state + last, b, end="DONE")
    assert code == 1 and "[Z1 #2] " in out


def test_only_the_rows_after_the_last_start_count(diff):
    """One START is no second run: the boot lines before it are compared."""
    ended = ROWS.replace("===== START", "===== START\x1b[0m")
    assert diff(ended.replace("OBSTRUCTED", "CLEAR") + ended, ROWS, end="DONE")[0] == 0
    cut = ended + ended.replace("===== DONE", "")
    assert diff(cut, cut, end="===== DONE")[0] == 2
    boot = "[E][ratgdo:1]: a fault at the boot\n" + ROWS
    assert diff(boot, ROWS, end="DONE")[0] == 1


BOOTED = """\
rst:0x1 (POWERON_RESET),boot:0x13 (SPI_FAST_FLASH_BOOT)
[I][app:125]: setup() finished successfully!
"""


@pytest.mark.parametrize(
    "line", [*BOOTED.splitlines(), "[I][app:254]: Rebooting safely"]
)
def test_a_restart_row_needs_a_boot_of_its_own(diff, line):
    row = ROWS.replace("Z2 busy line", "Z2 Restart, light on")
    booted = row.replace("[W][ratgdo:1]", f"{line}\n[W][ratgdo:1]")
    assert diff(booted, booted, end="DONE")[0] == 0
    # the boot that began the capture does not count
    code, out = diff(BOOTED + row, BOOTED + row, end="DONE")
    assert code == 2 and "Z2 Restart, light on' is void, it names a restart" in out


def test_only_a_proof_for_restarts_replaces_the_boot_check(diff):
    row = ROWS.replace("Z2 busy line", "Z2 Restart, light on")
    counted = row.replace("[W][ratgdo:1]", "app up=900 ms boots=2\n[W][ratgdo:1]")
    assert diff(counted, counted, "--proof", "Restart=boots=2", end="DONE")[0] == 0
    code, out = diff(row, row, "--proof", "Restart=boots=2", end="DONE")
    assert code == 2 and "no line matches 'boots=2'" in out
    code, out = diff(counted, counted, "--proof", "Z2=boots=2", end="DONE")
    assert code == 2 and "shows no boot" in out


def test_what_sets_up_the_next_row_proves_nothing(diff):
    marked = ROWS.replace(
        "[I][fk:1]: [120]", "[I][fk:1]: [110] ===== SETUP\n[I][fk:1]: [120]"
    )
    code, out = diff(marked, marked, end="DONE")
    assert code == 2 and "Z1 beam break' is void" in out
    quiet = ROWS.replace("[I][fk:1]: [200]", "[I][fk:1]: ===== SETUP\n[I][fk:1]: [200]")
    assert diff(quiet, quiet, end="DONE")[0] == 0


def test_a_proof_for_a_row_that_never_ran_is_an_error(diff):
    code, out = diff(ROWS, ROWS, "--proof", "motion=MOTION", end="DONE")
    assert code == 2 and "no row matches" in out


def test_the_same_rows_must_have_run(diff):
    other = ROWS.replace("Z2 busy line", "Z3 noise")
    code, out = diff(ROWS, other, end="DONE")
    assert code == 2 and "same rows" in out


def test_a_void_line_of_the_simulated_opener_refuses_the_capture(diff):
    void = ROWS + "[W][fk:1]: [400] VOID: 1 presses to ignore never came\n"
    code, out = diff(ROWS, void, end="DONE")
    assert code == 2 and "did not happen as asked" in out


CASES = """\
1766397600.123 H MARK CASE c1 A80 enc=0.0 try=0
1766397601.123 A LOG [D][ratgdo:1]: Door state=OPENING
1766397601.223 H MARK VERDICT c1: PASS
1766397602.123 H MARK CASE c2 A80 enc=1.0 try=0
1766397603.123 A LOG [D][ratgdo:1]: Door state=CLOSED
1766397603.223 H MARK VERDICT c2: PASS
1766397604.123 H DONE
"""


def test_the_cases_of_the_encoder_kit_are_rows(diff):
    other = CASES.replace("enc=1.0", "enc=2.0")
    assert diff(CASES, other, end="DONE")[0] == 0
    empty = "".join(x for x in CASES.splitlines(True) if "CLOSED" not in x)
    assert diff(empty, empty, end="DONE")[0] == 0  # the script judged it
    silent = "".join(x for x in CASES.splitlines(True) if " LOG " not in x)
    assert diff(silent, silent, end="DONE")[0] == 0
    invalid = empty.replace("c2: PASS", "c2: INVALID")
    code, out = diff(invalid, invalid, end="DONE")
    assert code == 2 and "row 'c2' is void" in out
    retry = CASES.replace(
        "1766397602.123 H", "1766397602.023 H MARK CASE c2 A80 try=0\n1766397602.123 H"
    )
    assert diff(CASES, retry, end="DONE")[0] == 0


def test_the_parent_and_set_up_marks_of_a_case_are_no_rows(diff):
    """`CASE c6` only groups the cases after it, and a set-up mark can have nothing behind it."""
    marks = CASES.replace(
        "1766397600.123 H MARK CASE c1",
        "1 H MARK CASE c6\n1 H MARK CASE c1 setup: open, then a close\n1 H MARK CASE c1",
    )
    code, out = diff(marks, marks, end="DONE")
    assert code == 0 and "not checked" not in out
    twice = CASES.replace("1766397604.123 H DONE\n", "") + CASES
    assert diff(CASES, twice, end="DONE")[0] == 2


@pytest.mark.parametrize(
    "name", ["END stop, beam blocked", "START at open", "DONE twice"]
)
def test_a_row_can_begin_with_the_word_of_a_bare_mark(diff, name):
    empty = ROWS.replace("===== DONE", f"===== {name}\n[I][fk:1]: [301] ===== DONE")
    code, out = diff(empty, empty, end="===== DONE$")
    assert code == 2 and f"row '{name}' is void" in out


def test_a_capture_without_rows_says_that_none_was_checked(diff):
    plain = "[D][ratgdo:1]: Door state=OPEN\nDONE\n"
    code, out = diff(plain, plain, end="DONE")
    assert code == 0 and "rows not checked" in out
    assert "rows not checked" not in diff(ROWS, ROWS, end="DONE")[1]
