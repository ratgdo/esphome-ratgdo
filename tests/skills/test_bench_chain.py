"""Tests for the hardware-test skill's bench_chain.py, with a stand-in esphome and serial capture."""

import json
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys
import time

import bench_chain as chain  # the path comes from conftest.py
import pytest

# compile: what the config says; upload: note the config, so a test sees what was flashed
ESPHOME = """
import json, os, pathlib, sys, time
action, config = sys.argv[1], pathlib.Path(sys.argv[2])
if action == "upload":
    with open(config.parent / "flashed", "a") as out:
        out.write(config.stem + "\\n")
    sys.exit()
says = config.read_text()
if says == "download":
    print("Downloading 1 library archive(s): some/lib", flush=True)
    time.sleep(60)
if says == "slow":
    (config.parent / "pid").write_text(str(os.getpid()))
    time.sleep(60)
if says == "lost":
    sys.exit()
if says not in ("good", "moved"):
    sys.exit(1)
image = config.with_suffix(".bin")
image.write_text("image of " + config.stem)
storage = config.parent / ".esphome" / "storage"
storage.mkdir(parents=True, exist_ok=True)
build = config.stem + "-build"
if says == "good":
    (config.parent / build / "src/esphome").mkdir(parents=True, exist_ok=True)
record = {"firmware_bin_path": str(image), "build_path": build}
(storage / (config.name + ".json")).write_text(json.dumps(record))
"""
CAPTURE = """
import pathlib, sys
pathlib.Path(sys.argv[3]).write_text("[I][fk:1]: ROWS DONE\\n")
"""


MAC = "24:6f:28:00:00:01"
ESPTOOL = """
import os, sys
with open(sys.argv[2] + ".esptool", "a") as out:
    out.write(" ".join(sys.argv[3:]) + "\\n")
if os.environ["BOARD_MAC"] == "none":
    sys.exit("Failed to connect")
print("Connected to ESP32 on", sys.argv[2])
print("MAC:                " + os.environ["BOARD_MAC"])
"""


@pytest.fixture
def bench(monkeypatch, tmp_path, capsys):
    """Runs the script's main() with arguments; gives the exit code and output."""
    (tmp_path / "esphome.py").write_text(ESPHOME)
    (tmp_path / "capture.py").write_text(CAPTURE)
    (tmp_path / "port").touch()
    (tmp_path / "bin").mkdir()
    (tmp_path / "bin" / "esptool.py").write_text(ESPTOOL)
    monkeypatch.setenv("PYTHONPATH", str(tmp_path / "bin"))
    monkeypatch.setenv("BOARD_MAC", MAC)
    esphome = shlex.join([sys.executable, str(tmp_path / "esphome.py")])
    monkeypatch.setattr(chain, "POLL", 0.02)
    monkeypatch.setattr(chain, "LOCKS", tmp_path)

    def run(command, *arguments):
        argv = ["bench_chain.py", command, str(tmp_path / "out"), *arguments]
        monkeypatch.setattr("sys.argv", [*argv, "--esphome", esphome])
        with pytest.raises(SystemExit) as stop:
            chain.main()
        return stop.value.code, capsys.readouterr().out

    def build(*options, **configs):
        for name, says in configs.items():
            (tmp_path / f"{name}.yaml").write_text(says)
        paths = [str(tmp_path / f"{name}.yaml") for name in configs]
        return run("build", *paths, *options)

    run.build = build
    run.chain = lambda *steps, end="ROWS DONE", wait="0.1", mac=MAC: run(
        "run",
        str(tmp_path / "port"),
        *steps,
        *("--mac", mac),
        *("--capture", str(tmp_path / "capture.py"), "--end", end, "--wait", wait),
    )
    run.path = tmp_path
    return run


def flashed(bench) -> list[str]:
    log = bench.path / "flashed"
    return log.read_text().split() if log.exists() else []


def test_only_images_that_built_are_flashed(bench):
    code, out = bench.build(good1="good", broken="bad", good2="good")
    assert code == 1
    assert "broken FAILED" in out
    code, out = bench.chain("good1:1", "broken:1", "good2:1")
    assert code == 1
    assert "step broken FAILED: its build failed (rc=1)" in out
    assert out.endswith("DONE 2 of 3, broken FAILED\n")
    assert flashed(bench) == ["good1", "good2"]


def test_a_build_that_downloads_is_stopped(bench):
    code, out = bench.build(fetches="download")
    assert code == 1
    assert "it started a download" in out


def test_an_image_that_cannot_be_read_fails_and_the_next_one_builds(bench):
    code, _ = bench.build(lost="lost", image="good")
    assert code == 1
    code, out = bench.chain("lost:1", "image:1")
    assert "step lost FAILED: its build failed (no image:" in out
    assert flashed(bench) == ["image"]


def test_the_flash_log_keeps_every_step(bench):
    bench.build(image="good")
    bench.chain("image:1")
    bench.chain("image:1")
    log = (bench.path / "out/image-flash.log").read_text()
    steps = [line for line in log.splitlines() if line.startswith("==")]
    assert steps == ["== MAC", "== flash", "== capture"]


def test_a_missing_result_ends_at_the_timeout(bench):
    code, out = bench.chain("never:1")
    assert code == 1
    assert "no build result in" in out
    assert flashed(bench) == []


def test_a_new_build_clears_the_old_result(bench):
    bench.build(image="good")
    bench.build(image="bad")
    assert json.loads((bench.path / "out/image.result").read_text())["error"] == "rc=1"


def test_an_image_overwritten_after_its_build_is_not_flashed(bench):
    bench.build(image="good")
    (bench.path / "image.bin").write_text("another tree's build")
    code, out = bench.chain("image:1")
    assert code == 1
    assert "changed after its build" in out
    assert flashed(bench) == []


def test_a_capture_without_the_end_marker_fails(bench):
    bench.build(image="good")
    code, out = bench.chain("image:1", end="SOMETHING ELSE")
    assert code == 1
    assert "INCOMPLETE" in out


def esptool_calls(bench) -> list[str]:
    return (bench.path / "port.esptool").read_text().splitlines()


def test_the_wrong_board_ends_the_chain_and_runs_its_own_image_again(bench):
    bench.build(image="good")
    code, _ = bench.chain("image:1", "erase:image:1", mac="24:6f:28:00:00:02")
    assert "wrong board" in str(code) and flashed(bench) == []
    assert esptool_calls(bench) == ["--after no-reset read-mac", "read-mac"]


def test_a_board_swapped_during_the_chain_is_not_written_and_ends_it(
    bench, monkeypatch
):
    bench.build(image="good")
    step = chain.run_step

    def swapped(*arguments):
        monkeypatch.setenv("BOARD_MAC", "24:6f:28:00:00:02")
        step(*arguments)

    monkeypatch.setattr(chain, "run_step", swapped)
    code, _ = bench.chain("erase:image:1", "image:1")
    assert "wrong board" in str(code) and flashed(bench) == []
    # Restarted once, not once for every step left
    assert esptool_calls(bench) == ["--after no-reset read-mac"] * 2 + ["read-mac"]


def test_a_board_swapped_after_the_erase_is_not_flashed(bench, monkeypatch):
    bench.build(image="good")
    call = chain.call

    def swapped(command, log, timeout, what):
        call(command, log, timeout, what)
        if what == "erase":
            monkeypatch.setenv("BOARD_MAC", "24:6f:28:00:00:02")

    monkeypatch.setattr(chain, "call", swapped)
    code, _ = bench.chain("erase:image:1")
    assert "wrong board" in str(code) and flashed(bench) == []


def test_a_board_that_does_not_answer_ends_the_chain(bench, monkeypatch):
    monkeypatch.setenv("BOARD_MAC", "none")
    bench.build(image="good")
    code, _ = bench.chain("image:1")
    assert "MAC failed" in str(code) and flashed(bench) == []


def test_a_mac_read_that_ends_half_way_restarts_the_board(bench, monkeypatch):
    calls = []
    failure = SystemExit(143)

    def half_way(command, log, timeout, what):
        if what == "MAC" and len(calls) == fails_at:
            raise failure
        calls.append(what)
        if what == "MAC":
            log.write_text(f"MAC: {MAC}")

    monkeypatch.setattr(chain, "call", half_way)
    monkeypatch.setattr(chain, "wait_for_image", lambda *_: {"image": "", "built": ""})
    fails_at = 0  # the first check is stopped
    bench.chain("image:1")
    assert calls == ["restart"]
    calls.clear()
    fails_at, failure = 1, RuntimeError("MAC failed")  # a step's own check fails
    bench.chain("image:1")
    assert calls == ["MAC", "restart"]


def test_a_missing_port_ends_the_chain(bench):
    (bench.path / "port").unlink()
    assert "no such port" in str(bench.chain("image:1")[0])


def test_only_a_board_left_in_its_bootloader_is_restarted(bench):
    bench.build(image="good", bad="bad")
    bench.chain("bad:1")
    assert esptool_calls(bench) == ["--after no-reset read-mac", "read-mac"]
    bench.chain("image:1", "bad:1")
    assert esptool_calls(bench)[2:] == ["--after no-reset read-mac"] * 2


def test_a_chain_stopped_while_it_waits_restarts_the_board(bench, monkeypatch):
    def stopped(*_):
        raise SystemExit(143)

    monkeypatch.setattr(chain, "wait_for_image", stopped)
    assert bench.chain("image:1")[0] == 143
    assert esptool_calls(bench) == ["--after no-reset read-mac", "read-mac"]


@pytest.mark.parametrize(("fails", "at"), [("erase", 1), ("flash", 2)])
def test_a_later_step_that_fails_before_its_flash_restarts_the_board(
    bench, monkeypatch, fails, at
):
    bench.build(image="good")
    call, done = chain.call, []

    def second_fails(command, log, timeout, what):
        done.append(what)
        if what == fails and done.count(what) == at:
            raise RuntimeError(f"{what} failed")
        call(command, log, timeout, what)

    monkeypatch.setattr(chain, "call", second_fails)
    code, out = bench.chain("image:1", "erase:image:1")
    assert code == 1 and f"{fails} failed" in out and "step image finished" in out
    assert esptool_calls(bench)[-1] == "read-mac"


def test_a_failed_restart_is_reported(bench, monkeypatch):
    def unplugged(*_):
        monkeypatch.setenv("BOARD_MAC", "none")
        raise RuntimeError("no image")

    monkeypatch.setattr(chain, "wait_for_image", unplugged)
    code, out = bench.chain("image:1")
    assert (
        code == 1 and "may still be in its bootloader" in out and "DONE 0 of 1" in out
    )


def test_the_mac_may_be_typed_in_capitals(bench):
    bench.build(image="good")
    assert bench.chain("image:1", mac=MAC.upper())[0] == 0


def test_a_second_chain_on_the_port_is_refused(bench):
    bench.build(image="good")
    lock = Path(bench.path) / "bench-port.lock"
    with chain.locked(lock, wait=False):
        code, _ = bench.chain("image:1")
    assert "held by another chain" in code
    assert flashed(bench) == []


def test_a_bad_step_stops_before_anything(bench):
    assert "bad step" in bench.chain("image")[0]


def test_stopping_a_build_stops_its_compile(bench):
    config, pid = bench.path / "slow.yaml", bench.path / "pid"
    config.write_text("slow")
    esphome = shlex.join([sys.executable, str(bench.path / "esphome.py")])
    locked = ["--lock", str(bench.path / "build.lock"), "--esphome", esphome]
    script = subprocess.Popen(
        [sys.executable, chain.__file__, "build", str(bench.path), str(config), *locked]
    )
    end = time.monotonic() + 20
    while not (pid.exists() and pid.read_text()) and time.monotonic() < end:
        time.sleep(0.05)
    script.terminate()
    assert script.wait(timeout=20) == 143
    with pytest.raises(ProcessLookupError):
        os.kill(int(pid.read_text()), signal.SIGCONT)


def test_two_configs_with_one_name_are_refused(bench):
    (bench.path / "other").mkdir()
    for folder in (bench.path, bench.path / "other"):
        (folder / "image.yaml").write_text("good")
    code, _ = bench(
        "build", str(bench.path / "image.yaml"), str(bench.path / "other/image.yaml")
    )
    assert "share a file name" in code
    assert not (bench.path / "out/image.result").exists()


def test_a_second_step_of_an_image_keeps_the_first_capture(bench):
    bench.build(image="good")
    code, _ = bench.chain("image:1", "image:1", end="^.*ROWS DONE$")
    assert code == 0
    assert (bench.path / "out/image.txt").exists()
    assert (bench.path / "out/image-2.txt").exists()


def test_an_image_that_cannot_log_the_judged_line_is_not_flashed(bench):
    code, out = bench.build(
        "--has", "image of", "--has", "beam", beam="good", no="good"
    )
    assert code == 1
    assert "build beam: ok" in out
    assert "build no: the image does not hold ['beam']" in out
    assert bench.chain("beam:1", "no:1")[0] == 1
    assert flashed(bench) == ["beam"]


def component(folder: Path, **files: str) -> Path:
    """A ratgdo component with these C++ files, as a checkout and as a build hold it."""
    for root in (
        folder / "components/ratgdo",
        folder / "src/esphome/components/ratgdo",
    ):
        root.mkdir(parents=True)
        for name, text in files.items():
            (root / f"{name}.h").write_text(text)
    return folder


def test_an_image_of_another_tree_is_not_flashed(bench):
    tree = component(bench.path / "pr", door="new", unused="x")
    component(bench.path / "good-build", door="new")
    component(bench.path / "github-build", door="old")
    component(bench.path / "extra-build", door="new", gone="x")
    names = ("good", "github", "extra", "empty")
    trees = [f"--tree={name}={tree}" for name in names]
    code, out = bench.build(*trees, **dict.fromkeys(names, "good"))
    assert code == 1
    assert "build good: ok" in out
    assert "build github: components/ratgdo/door.h is not from" in out
    assert "build extra: components/ratgdo/gone.h is not from" in out
    assert "build empty: no ratgdo component in" in out
    code, out = bench.chain("github:1", "good:1")
    assert flashed(bench) == ["good"]


def test_a_ratgdo_image_needs_its_checkout_named(bench):
    component(bench.path / "main-build", door="old")
    code, out = bench.build(main="good", opener="good")
    assert code == 1
    assert "it holds ratgdo, name its checkout: --tree main=DIR" in out
    assert "build opener: ok" in out


def test_an_image_without_its_sources_is_not_trusted(bench):
    code, out = bench.build(image="moved")
    assert code == 1
    assert "build image: no sources in" in out


def test_a_tree_must_be_a_checkout_and_name_a_config(bench, capsys):
    tree = component(bench.path / "pr")
    code, _ = bench.build(f"--tree=typo={tree}", image="good")
    assert code == "--tree for typo, which no config is"
    for wrong in (str(tree), f"image={bench.path}"):
        assert bench.build(f"--tree={wrong}", image="good")[0] == 2


def test_an_update_is_skipped_when_the_step_under_it_failed(bench):
    bench.build(main="good", broken="bad", pr="good")
    (bench.path / "out/pr.txt").write_text("an older run")
    code, out = bench.chain("broken:1", "over:pr:1", "over:pr:1")
    assert code == 1
    assert "step pr FAILED: skipped, broken before it failed" in out
    assert "step pr-2 FAILED: skipped, pr before it failed" in out
    assert not (bench.path / "out/pr.txt").exists()
    assert flashed(bench) == []
    assert bench.chain("main:1", "over:pr:1")[0] == 0
    assert flashed(bench) == ["main", "pr"]
    assert not any("erase" in call for call in esptool_calls(bench))
    assert "no step before it" in bench.chain("over:pr:1")[0]


def test_a_timed_out_command_leaves_no_worker(tmp_path):
    log = tmp_path / "log"
    # A shell starts well within the second, also on a busy machine
    with pytest.raises(RuntimeError, match="timeout"):
        chain.call(["sh", "-c", "sleep 60 & echo $!; wait"], log, 1, "flash")
    pid = int(log.read_text().split()[-1])
    with pytest.raises(ProcessLookupError):
        for _ in range(50):
            os.kill(pid, 0)
            time.sleep(0.05)


def test_a_command_that_ended_unnoticed_is_no_error(tmp_path):
    """Nothing has waited for it yet, so its group is still there, with no process left to stop."""
    with (tmp_path / "log").open("wb") as out, chain.started(["true"], out) as process:
        time.sleep(0.5)
    assert process.returncode == 0


def test_a_failed_step_leaves_no_older_capture(bench):
    bench.build(image="good")
    assert bench.chain("image:1")[0] == 0
    bench.build(image="bad")
    assert bench.chain("image:1")[0] == 1
    assert not (bench.path / "out/image.txt").exists()


def test_a_stopped_build_still_writes_every_result(bench, monkeypatch):
    def stop(*_args):
        raise SystemExit(143)

    monkeypatch.setattr(chain, "compile_one", stop)
    bench.build(one="good", two="good")
    for name in ("one", "two"):
        result = json.loads((bench.path / f"out/{name}.result").read_text())
        assert result["error"] == "the build was stopped"


@pytest.mark.parametrize(
    "line",
    [
        "INFO Downloading 3 library archive(s): a/b",
        "INFO Downloading https://example.com/tool.tar.gz",
        "Downloading  [####################################]  100%",
        "429 Client Error: Too Many Requests",
    ],
)
def test_every_kind_of_download_is_seen(line):
    assert chain.DOWNLOAD.search(line)


def test_a_command_that_ignores_the_stop_is_killed(tmp_path, monkeypatch):
    monkeypatch.setattr(chain, "STOP_WAIT", 0.2)
    code = (
        "import signal, time; signal.signal(signal.SIGTERM, signal.SIG_IGN);"
        " print('ready', flush=True); time.sleep(60)"
    )
    log = tmp_path / "log"
    with log.open("wb") as out, chain.started([sys.executable, "-c", code], out) as p:
        while "ready" not in log.read_text():
            time.sleep(0.01)
    assert p.returncode == -signal.SIGKILL


def test_a_missing_config_replaces_its_old_result_and_the_next_one_builds(bench):
    bench.build(gone="good", image="good")
    (bench.path / "gone.yaml").unlink()
    paths = [str(bench.path / f"{name}.yaml") for name in ("gone", "image")]
    code, _ = bench("build", *paths)
    assert code == 1
    code, out = bench.chain("gone:1", "image:1")
    assert "step gone FAILED: its build failed (no image:" in out
    assert "step image flashes" in out and ", built 20" in out
    assert flashed(bench) == ["image"]
