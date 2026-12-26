"""Tests for the hardware-test skill's move_check.py."""

import move_check as mc  # the path comes from conftest.py
import pytest


def drive_log(*positions, op="IS_OPENING", start=0.0, end=1.0) -> str:
    """drive.py's timeline of one move."""
    shown = [(start, "IDLE"), *[(p, op) for p in positions], (end, "IDLE")]
    return "10:00:00.000 RUN START\n" + "".join(
        f"10:00:01.000 STATE door={s}\n" for s in shown
    )


UP = [i / 10 for i in range(10)]
OPENING = drive_log(*UP)


@pytest.fixture
def check(monkeypatch, tmp_path, capsys):
    """Runs main() on one log: its exit code and output."""

    def _check(text, *options):
        log = tmp_path / "log"
        log.write_text(text)
        monkeypatch.setattr("sys.argv", ["move_check.py", str(log), *options])
        with pytest.raises(SystemExit) as stop:
            mc.main()
        return stop.value.code, capsys.readouterr().out

    return _check


def test_a_position_that_follows_is_right(check):
    assert check(OPENING)[0] == 0
    closing = drive_log(*UP[::-1], op="IS_CLOSING", start=1.0, end=0.0)
    assert check(closing)[0] == 0


def test_a_position_that_runs_back_is_bad_though_the_end_is_right(check):
    """A and B swapped: the end report puts the position right."""
    code, out = check(drive_log(*[0.5 - p / 2 for p in UP], start=0.5))
    assert code == 1 and "ran back" in out


def test_a_position_that_only_jumps_at_the_end_is_bad(check):
    """A and B swapped from CLOSED: the count leaves the range below 0, so the position stays at 0."""
    code, out = check(drive_log(0.0, 0.0, 0.0))
    assert code == 1 and "did not follow" in out


def test_one_step_back_is_no_fault(check):
    assert check(drive_log(0.1, 0.09, *UP[2:]))[0] == 0


@pytest.mark.parametrize(
    "line",
    [
        "1766397600.123 A ST cover:Door pos={:.3f} op={}",
        "[I][fk:1]: [320] CPOS ratgdo={:.3f} op={} fake=500",
        "[I][bench:1]: COVER position={:.2f} op={}",
    ],
)
def test_the_other_logs_are_read_too(check, line):
    ops = ("IS_OPENING", "IDLE") if "ST" in line else ("1", "0")
    good = [(p, ops[0]) for p in UP] + [(1.0, ops[1])]
    bad = [(1 - p, op) for p, op in good]
    assert check("\n".join(line.format(*x) for x in good))[0] == 0
    assert check("\n".join(line.format(*x) for x in bad))[0] == 1


@pytest.mark.parametrize("text", ["", "10:00:01.000 STATE door=(0.0, 'IDLE')\n"])
def test_a_log_without_a_move_proves_nothing(check, text):
    code, out = check(text)
    assert code == 2 and "INCOMPLETE" in out


def test_too_few_or_too_short_moves_are_incomplete(check):
    assert check(OPENING, "--moves", "2")[0] == 2
    assert check(drive_log(0.05, 0.1, end=0.1))[0] == 2


def test_the_calibration_moves_can_be_left_out(check):
    text = drive_log(0.0) + OPENING.split("\n", 1)[1]
    assert check(text)[0] == 1
    assert check(text, "--last", "1")[0] == 0


def test_only_the_last_run_counts(check):
    bad = drive_log(0.4, 0.3, 0.2, 0.1, start=0.5)
    assert check(bad + OPENING)[0] == 0
    assert check(OPENING + "10:01:00.000 RUN START\n")[0] == 2


def test_a_boot_ends_the_move(check):
    """The position shown after a restart is not where the move before it ended."""
    moving = drive_log(0.5, 0.55, 0.6, start=0.5).rsplit("10:00:01", 1)[0]
    after = "10:00:09.000 STATE door=(0.0, 'IDLE')\n" + OPENING.split("\n", 1)[1]
    assert check(moving + after)[0] == 1
    boot = "[I][app:1]: setup() finished successfully!\n"
    assert check(moving + boot + after)[0] == 0


def test_the_last_position_of_the_move_before_a_turn_does_not_count(check):
    """A door that is turned can show one more step the old way, with the new operation."""
    up = drive_log(*UP[:6]).rsplit("10:00:01", 1)[0]
    down = drive_log(0.6, *UP[5:0:-1], op="IS_CLOSING", end=0.0)
    turned = up + "".join(down.splitlines(True)[2:])
    assert check(turned, "--moves", "2")[0] == 0


@pytest.mark.parametrize(("back", "code"), [(0.5, 0), (0.3, 1)])
def test_a_turned_door_may_run_back_a_little_first(check, back, code):
    """The door turns 0.1 before the operation changes, not 0.3."""
    up = drive_log(*UP[:7], back).rsplit("10:00:01", 1)[0]
    down = drive_log(back, back - 0.1, back - 0.2, op="IS_CLOSING", end=0.0)
    assert check(up + "".join(down.splitlines(True)[2:]))[0] == code


def test_a_gap_in_the_log_is_not_a_jump(check):
    assert check(drive_log(0.0, 0.09, 0.5, 0.57, 0.63, 0.7, 0.76, 0.82))[0] == 0
