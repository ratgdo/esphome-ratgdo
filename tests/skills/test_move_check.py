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
    ("line", "opening", "idle"),
    [
        (
            "1766397600.123 A ST cover:Door pos={:.3f} op={}",
            "IS_OPENING",
            "IDLE",
        ),
        ("[I][fk:1]: [320] CPOS ratgdo={:.3f} op={} fake=500", "1", "0"),
    ],
)
def test_the_other_logs_are_read_too(check, line, opening, idle):
    good = [(p, opening) for p in UP] + [(1.0, idle)]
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


def test_only_the_last_run_counts(check):
    bad = drive_log(0.4, 0.3, 0.2, 0.1, start=0.5)
    assert check(bad + OPENING)[0] == 0
    assert check(OPENING + "10:01:00.000 RUN START\n")[0] == 2


def test_only_the_rows_after_the_last_start_count(check):
    """A capture can hold the rows more than once; what comes before the first START is their boot."""
    start = "[I][fk:1]: [100] ===== START\x1b[0m\n"
    bad, good = drive_log(0.4, 0.3, 0.2, start=0.5).split("\n", 1)[1], FOLLOWS
    assert check(start + bad + start + good)[0] == 0
    assert check(start + good + start)[0] == 2
    assert check(bad + start + good)[0] == 1
    learned = "Set OPENING duration: 0.0s\n" + start + good + start
    assert skipped(learned + JUMP_UP.replace(STEPS, "")) == ["nothing learned yet"]


def test_a_boot_ends_the_move(check):
    """The position shown after a restart is not where the move before it ended."""
    moving = drive_log(0.5, 0.52, start=0.5).rsplit("10:00:01", 1)[0]
    after = "10:00:09.000 STATE door=(0.0, 'IDLE')\n" + OPENING.split("\n", 1)[1]
    assert check(moving + after)[0] == 1
    boot = "[I][app:1]: setup() finished successfully!\n"
    assert check(moving + boot + after)[0] == 0
    assert check(OPENING + boot + FOLLOWS.split("\n", 1)[1])[0] == 0


@pytest.mark.parametrize(("first", "code"), [(0.3, 1), (0.46, 0)])
def test_a_jump_back_that_comes_with_the_operation_counts(check, first, code):
    """The position at rest is where the move starts."""
    log = drive_log(first, 0.6, 0.7, 0.8, start=0.5)
    assert check(log)[0] == code


@pytest.mark.parametrize(
    ("shown", "end"),
    [
        ((1.0,), 1.0),  # the whole jump comes with the operation
        ((0.0, 0.3, 0.6, 0.9), 0.5),  # back as the move ends
    ],
)
def test_the_positions_at_rest_around_a_move_count(check, shown, end):
    assert check(drive_log(*shown, end=end))[0] == 1


def turned(up: list, down: list) -> str:
    """The door opens, and turns with no rest between."""
    shown = [(0.0, "IDLE"), *[(p, "IS_OPENING") for p in up]]
    shown += [*[(p, "IS_CLOSING") for p in down], (0.0, "IDLE")]
    return "".join(f"STATE door={s}\n" for s in shown)


def test_the_last_position_of_the_move_before_a_turn_does_not_count(check):
    """A door that is turned can show one more step the old way, with the new operation."""
    log = turned(UP[:6], [0.6, *UP[5:0:-1]])
    assert check(log, "--moves", "2")[0] == 0


@pytest.mark.parametrize(("back", "code"), [(0.5, 0), (0.3, 1)])
def test_a_turned_door_may_run_back_a_little_first(check, back, code):
    """The door turns 0.1 before the operation changes, not 0.3."""
    assert check(turned([*UP[:7], back], [back, 0.2, 0.1]))[0] == code


def test_the_first_position_after_a_turn_is_not_the_end_of_the_move_before(check):
    assert check(turned(UP[:7], [0.4, 0.2, 0.1]), "--moves", "2")[0] == 0


def test_a_jump_right_before_a_turn_is_bad(check):
    """The first position of the new move is not between the ends of the one before."""
    assert check(turned([0.0, 0.4], [0.05, 0.02]))[0] == 1


def test_a_gap_in_the_log_is_not_a_jump(check):
    assert check(drive_log(0.0, 0.09, 0.5, 0.57, 0.63, 0.7, 0.76, 0.82))[0] == 0


UNLEARNED = "[D][ratgdo:62]: Encoder: no saved calibration\n"
UPPER = "[D][ratgdo:264]: Encoder: initial upper(max) boundary set to 72\n"
LOWER = "[D][ratgdo:264]: Encoder: initial lower(min) boundary set to 0\n"
STEPS = "[D][ratgdo:223]: Encoder: step=5 min=0 max=72\n"
JUMP_UP = (
    "STATE door=(0.0, 'IDLE')\nSTATE door=(0.0, 'IS_OPENING')\n"
    f"{STEPS}STATE door=(1.0, 'IDLE')\n"
)
JUMP_DOWN = f"STATE door=(1.0, 'IS_CLOSING')\n{STEPS}STATE door=(0.0, 'IDLE')\n"
FOLLOWS = OPENING.split("\n", 1)[1]


def skipped(log: str) -> list[str]:
    return [v["skipped"] for v in mc.read(log.splitlines())]


def test_a_jump_before_the_encoder_has_learned_its_ends_is_not_judged(check):
    log = UNLEARNED + JUMP_UP + UPPER + JUMP_DOWN + LOWER + FOLLOWS + STEPS
    assert skipped(log) == ["nothing learned yet"] * 2 + [""]
    code, out = check(log)
    assert code == 0 and "1 judged, 2 not judged" in out
    assert check(log + JUMP_UP)[0] == 1
    assert check(UNLEARNED + JUMP_UP)[0] == 2


def test_the_line_that_learns_an_end_tells_too():
    """drive.py connects after the boot and never sees `no saved calibration`."""
    assert skipped(JUMP_UP + UPPER + JUMP_DOWN + LOWER) == ["nothing learned yet"] * 2


def test_a_position_that_runs_back_is_bad_before_a_calibration_too(check):
    assert check(UNLEARNED + STEPS + drive_log(*UP[::-1]).split("\n", 1)[1])[0] == 1


def test_a_move_without_steps_puts_the_count_off(check):
    """A restart during a move: the simulated door goes on without its encoder."""
    rest = STEPS + "Encoder stopped: step=5\n"
    log = FOLLOWS + rest + JUMP_UP.replace(STEPS, "") + JUMP_DOWN
    assert [bool(x) for x in skipped(log)] == [False, True, True]
    assert skipped(log + UNLEARNED + UPPER + LOWER + JUMP_UP)[-1] == ""


@pytest.mark.parametrize(
    ("flags", "why"),
    [
        ("min_cal=7 max_cal=1", ""),
        ("min_cal=6 max_cal=1", "nothing learned yet"),
        ("min_cal=7 max_cal=0", "nothing learned yet"),
    ],
)
def test_a_boot_says_which_ends_are_learned(flags, why):
    """Bit 0 is the end; the others are the direction."""
    boot = f"rst:0xc\nEncoder: loaded cal min=0 max=72 last=0 {flags}\n"
    assert skipped(UNLEARNED + boot + JUMP_UP) == [why]
    assert skipped(boot + JUMP_UP) == [why]


def test_the_end_that_the_boot_lacks_is_learned_later():
    boot = "Encoder: loaded cal min=0 max=72 last=72 min_cal=6 max_cal=1\n"
    log = boot + JUMP_DOWN + LOWER + JUMP_UP
    assert skipped(log) == ["nothing learned yet", ""]


def test_a_new_calibration_forgets_the_move_without_steps_right_before_it():
    dead = STEPS + "Encoder stopped: step=5\n" + JUMP_UP.replace(STEPS, "")
    log = dead + UNLEARNED + JUMP_DOWN + LOWER + JUMP_UP + UPPER + JUMP_DOWN
    assert skipped(log) == ["no encoder step", *["nothing learned yet"] * 2, ""]


def test_a_new_calibration_does_not_excuse_the_move_before_it():
    assert skipped(JUMP_UP + UNLEARNED + UPPER) == [""]
    start, end = JUMP_UP.split(STEPS)
    assert skipped(start + UNLEARNED + STEPS + end + UPPER) == ["nothing learned yet"]


DURATION_FORMS = pytest.mark.parametrize(
    ("text", "unit"), [("Set OPENING duration: ", "s"), ("STATE opening_duration=", "")]
)


@DURATION_FORMS
def test_a_jump_without_a_learned_duration_is_not_judged(text, unit):
    """No encoder: the position is an estimate from the duration, one for each way."""
    up, down = (x.replace(STEPS, "") for x in (JUMP_UP, JUMP_DOWN))
    assert skipped(f"{text}0.0{unit}\n{up}") == ["nothing learned yet"]
    log = f"{text}0.0{unit}\n{up}{text}8.0{unit}\n{up}{down}"
    assert skipped(log) == ["nothing learned yet", "", ""]


@DURATION_FORMS
def test_a_duration_that_was_known_does_not_excuse_the_move_before_it(text, unit):
    """It is logged at every boot, and when a plan sets it."""
    up = JUMP_UP.replace(STEPS, "")
    known, zero = f"{text}8.0{unit}\n", f"{text}0.0{unit}\n"
    assert skipped(known + up + known) == [""]
    assert skipped(known + up + zero + up + known) == ["", "nothing learned yet"]
    assert skipped(known + up + zero + known) == [""]
    start, end = up.rsplit("STATE", 1)
    assert skipped(f"{known}{start}{zero}STATE{end}{known}") == ["nothing learned yet"]


def test_a_duration_first_seen_after_a_boot_was_not_learned_by_the_move_before_it():
    up = JUMP_UP.replace(STEPS, "")
    assert skipped(up + "rst:0xc (SW_CPU_RESET)\nSet OPENING duration: 8.0s\n") == [""]


@pytest.mark.parametrize(
    "burst", ["SENT back\n", "[D][button:23]: 'Enc back' Pressed.\n"]
)
def test_a_burst_that_moved_nothing_does_not_excuse_the_next_move(burst):
    assert skipped(burst + "Encoder stopped: step=5\n" + JUMP_UP) == [""]
    assert skipped(burst + "rst:0xc (SW_CPU_RESET)\n" + JUMP_UP) == [""]


@pytest.mark.parametrize(
    "burst", ["SENT back\n", "[D][button:23]: 'Enc back' Pressed.\n"]
)
def test_a_burst_of_the_fake_encoder_is_not_judged(burst):
    """drive.py's fwd and back run a whole travel in 0.2 s."""
    assert [bool(x) for x in skipped(burst + JUMP_UP + JUMP_DOWN)] == [True, False]
    assert skipped(JUMP_UP.replace(STEPS, burst + STEPS))[0]


@pytest.mark.parametrize("before", ["", "Encoder stopped: step=5\n"])
def test_a_step_before_the_report_belongs_to_the_next_move(before):
    """The encoder can be ahead of the opener's report; the move before it still had no step."""
    dead = JUMP_UP.replace(STEPS, "")
    log = FOLLOWS.replace("IS_OPENING')\n", f"IS_OPENING')\n{STEPS}", 1) + before + dead
    assert skipped(log + STEPS + JUMP_DOWN) == [
        "",
        "no encoder step",
        "the door moved without encoder steps before, so the count is off",
    ]


@pytest.mark.parametrize(
    "end", ["Encoder stopped: step=72\n", "rst:0xc (SW_CPU_RESET)\n"]
)
def test_the_last_steps_of_a_move_are_not_the_next_ones(end):
    log = FOLLOWS + STEPS + end + JUMP_UP.replace(STEPS, "")
    assert skipped(log)[-1] == "no encoder step"


@pytest.mark.parametrize(
    "lines",
    [
        "STATE encoder=-117.0\n",  # the first one a client gets
        "STATE encoder=5.0\nrst:0xc (SW_CPU_RESET)\nSTATE encoder=0.0\n",
        "Encoder: step=5 min=0 max=72 dist_closed=5 dist_open=67 reversed=0\n",
    ],
)
def test_an_encoder_line_without_a_step_is_no_step(lines):
    assert skipped(lines + JUMP_UP.replace(STEPS, "")) == ["no encoder step"]


def test_the_count_at_rest_is_where_the_travel_starts():
    """72 at rest, and only 52 was logged: the door went 20 steps while its position stayed."""
    step = "Encoder: step={} min=0 max=72".format
    log = [step(72), "Encoder stopped: step=72"]
    log += stopped(6, step(52), op="IS_CLOSING", at=1.0).splitlines()
    assert mc.read(log)[0]["bad"]


def test_the_line_of_a_sync_still_gives_the_range_and_the_count():
    sync = "Encoder: step=5 min=0 max=72 dist_closed=5 dist_open=67 reversed=0\n"
    log = stopped(
        20, sync, "STATE encoder=5.0", "STATE encoder=-20.0", "STATE encoder=-40.0"
    )
    (verdict,) = mc.read(log.splitlines())
    assert verdict["bad"]


def test_a_bad_move_wins_over_too_few_moves(check):
    code, out = check(drive_log(*UP[::-1]), "--moves", "5")
    assert code == 1 and "INCOMPLETE" in out


def stopped(seconds: int, *extra, op="IS_OPENING", at=0.0, moved=0.0) -> str:
    """A door stopped on its way, with its position shown at `at`, then `moved` on."""
    return "".join(
        f"{line}\n"
        for line in (
            "23:59:58.000 STATE opening_duration=13.5",
            "23:59:58.000 STATE closing_duration=13.5",
            f"23:59:58.500 STATE door=({at}, '{op}')",
            *extra,
            f"00:00:{seconds - 1.5:06.3f} STATE door=({at + moved}, 'IDLE')",
        )
    )


def test_a_door_that_moves_while_its_position_stays_is_bad(check):
    """No encoder: the time against the known duration says how far it went."""
    code, out = check(stopped(6))
    assert code == 1 and "did not follow" in out
    assert check(stopped(6, op="IS_CLOSING", at=1.0))[0] == 1


def test_a_move_still_going_at_the_end_is_judged_by_the_last_time(check):
    going = stopped(6).rsplit("00:00", 1)[0]
    assert check(going + "00:00:00.000 CHECK\n")[0] == 2
    assert check(going + "00:00:05.000 CHECK\nno time here\n")[0] == 1


@pytest.mark.parametrize(
    "log",
    [
        stopped(2),  # 0.15 of the travel
        stopped(6, moved=0.1),
        stopped(6, at=1.0),  # shown at the end it opens to
        stopped(6).replace("duration=13.5", "duration=0.0"),
        "\n".join(x.split(" ", 1)[1] for x in stopped(6).splitlines()),  # no clock
    ],
)
def test_a_short_move_is_not_judged(check, log):
    code, out = check(log)
    assert code == 2 and "too short to judge" in out


@pytest.mark.parametrize(("last", "why"), [(-30, ""), (-5, "too short to judge")])
def test_the_count_says_how_far_a_door_went(last, why):
    """Swapped wires from CLOSED: the count leaves the range, the position stays at 0. The time says nothing here:
    the move ends seconds after its last step."""
    steps = [f"Encoder: step={i} min=0 max=72" for i in (-1, last)]
    (verdict,) = mc.read(stopped(20, *steps).splitlines())
    assert verdict["skipped"] == why and bool(verdict["bad"]) == (not why)
