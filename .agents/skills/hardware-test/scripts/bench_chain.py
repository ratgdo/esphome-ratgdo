"""Build images one at a time, and flash and capture them one after another without watching.

  bench_chain.py build DIR CONFIG.yaml... --tree NAME=CHECKOUT ... [--has TEXT ...] [--esphome CMD] [--lock FILE]
                 [--allow-downloads]
  bench_chain.py run DIR PORT STEP... --mac MAC --capture SERIAL_CAPTURE_PY --end REGEX [--wait S] [--esphome CMD]

build compiles each config under a machine-wide lock, so two sessions never compile at once, and writes
DIR/NAME.result (NAME is the config's file name without .yaml) when that image is done, failed ones too.
A build that starts to download a library is stopped and counts as failed: seed the build instead, or pass
--allow-downloads. Give --has the text of each log line that a row will be judged by, up to its first `%`
(--has 'Door action: '): an image without it cannot log it, and fails here instead of after the run.
A ratgdo image needs --tree too, the checkout that NAME is to be built from. A config whose source was not switched
takes main from GitHub without a word, so an image fails when a C++ file of its component differs from the checkout's.

run takes STEPs as NAME:SECONDS, or erase:NAME:SECONDS to erase the flash first. For an update, over:NAME:SECONDS
goes over what the step before it left, and is skipped when that step failed. Each step waits for its own
image's result, up to --wait seconds, so start `build` first: it clears the old results at once. A board on
PORT that does not have --mac ends the chain before anything is written. The step then flashes that image
over PORT, resets the board and captures SECONDS of serial into DIR/NAME.txt (NAME-2.txt for its second
step) with the ESPHome hardware test skill's serial_capture.py. A failed build, flash or capture, or a
capture without a line matching --end, fails that step only. A second chain on the same port is refused.

run's interpreter needs esptool. The board is checked once before the first step too, and a wrong board or port
ends the chain there.

Both exit 0 only when every image or step went through, and name the ones that did not.
"""

import argparse
import contextlib
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import signal
import subprocess
import sys
import time

# The bare word too: PlatformIO names no address when it fetches a tool
DOWNLOAD = re.compile(r"\bDownloading\b|\b429 Client Error")
STOP_WAIT = 10  # s for a stopped command to exit before it is killed
STEP = re.compile(r"(?:(erase|over):)?([^:]+):(\d+)")
POLL = 1.0
# Not TMPDIR: two sessions with their own would not see each other's locks
LOCKS = Path("/tmp")


def say(text: str) -> None:
    print(f"{time.strftime('%H:%M:%S')} {text}", flush=True)


@contextlib.contextmanager
def locked(path: Path, wait: bool):
    """Hold an flock on path; the system drops it when the script dies, however it dies."""
    with path.open("a", encoding="utf-8") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | (0 if wait else fcntl.LOCK_NB))
        except BlockingIOError:
            raise SystemExit(
                f"{path} is held by another chain; nothing was done"
            ) from None
        yield


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def stop_group(group: int, sig: signal.Signals) -> None:
    # macOS raises PermissionError when only ended, unreaped processes are left in the group
    with contextlib.suppress(ProcessLookupError, PermissionError):
        os.killpg(group, sig)


@contextlib.contextmanager
def started(command: list[str], out):
    """The command in its own process group, all of it stopped on the way out: a worker it left behind
    would keep the port."""
    process = subprocess.Popen(
        command, stdout=out, stderr=subprocess.STDOUT, start_new_session=True
    )
    try:
        yield process
    finally:
        stop_group(process.pid, signal.SIGTERM)
        with contextlib.suppress(subprocess.TimeoutExpired):
            process.wait(STOP_WAIT)
        # Also reaches a worker that outlived the command
        stop_group(process.pid, signal.SIGKILL)
        process.wait()


def compile_one(command: list[str], log: Path, allow_downloads: bool) -> None:
    """Run a compile into log; RuntimeError when it fails, or starts a download and is stopped."""
    with log.open("wb") as out, started(command, out) as process:
        while True:
            code = process.poll()
            if not allow_downloads and DOWNLOAD.search(
                log.read_text(encoding="utf-8", errors="replace")
            ):
                raise RuntimeError("it started a download")
            if code:
                raise RuntimeError(f"rc={code}")
            if code == 0:
                return
            with contextlib.suppress(subprocess.TimeoutExpired):
                process.wait(timeout=POLL)


def last_build(config: Path) -> tuple[Path, Path]:
    """The image and the build folder ESPHome recorded for this config's last build."""
    storage = config.parent / ".esphome" / "storage" / f"{config.name}.json"
    record = json.loads(storage.read_text(encoding="utf-8"))
    return Path(record["firmware_bin_path"]), config.parent / record["build_path"]


def check_tree(name: str, folder: Path, tree: Path | None) -> None:
    """RuntimeError when the ratgdo component in this build is not the checkout's. ESPHome copies its C++ files as
    they are, without the ones a build does not use."""
    sources = folder / "src" / "esphome"
    if not sources.is_dir():
        raise RuntimeError(f"no sources in {sources}, so nothing shows what it holds")
    built = sources / "components" / "ratgdo"
    files = [path for path in built.rglob("*") if path.is_file()]
    if tree is None:
        if files:
            raise RuntimeError(f"it holds ratgdo, name its checkout: --tree {name}=DIR")
        return
    if not files:
        raise RuntimeError(f"no ratgdo component in {built}")
    source = tree / "components" / "ratgdo"
    for path in files:
        own = source / path.relative_to(built)
        if not own.is_file() or own.read_bytes() != path.read_bytes():
            raise RuntimeError(f"{own.relative_to(tree)} is not from {tree}")


def write_result(directory: Path, name: str, result: dict) -> None:
    """Renamed into place, so a waiting chain never reads half a result."""
    partial = directory / f"{name}.result.part"
    partial.write_text(json.dumps(result), encoding="utf-8")
    partial.rename(directory / f"{name}.result")


def build(args: argparse.Namespace) -> list[str]:
    args.dir.mkdir(parents=True, exist_ok=True)
    configs = [config.resolve() for config in args.configs]
    # Before anything can stop the build, or a waiting chain would flash an older image
    for config in configs:
        (args.dir / f"{config.stem}.result").unlink(missing_ok=True)
    if len({config.stem for config in configs}) < len(configs):
        raise SystemExit(
            "two configs share a file name, and so their results; rename one"
        )
    trees = dict(args.tree)
    if unknown := trees.keys() - {config.stem for config in configs}:
        raise SystemExit(f"--tree for {', '.join(sorted(unknown))}, which no config is")
    failed = []
    for i, config in enumerate(configs):
        name = config.stem
        command = [*shlex.split(args.esphome), "compile", str(config)]
        log = args.dir / f"{name}-build.log"
        result = {"config": str(config)}
        # A failure is a result too: a waiting chain would otherwise wait out its limit
        try:
            config.stat()  # a missing config fails here, with its own result
            with locked(args.lock, wait=True):
                compile_one(command, log, args.allow_downloads)
                image, folder = last_build(config)
                check_tree(name, folder, trees.get(name))
                data = image.read_bytes()
                if lacks := [text for text in args.has if text.encode() not in data]:
                    raise RuntimeError(f"the image does not hold {lacks}")
                built = time.strftime("%Y-%m-%d %H:%M:%S")
                result |= {
                    "image": str(image),
                    "sha256": sha256(image),
                    "built": built,
                }
        except RuntimeError as err:
            result["error"] = str(err)
        except (OSError, KeyError, ValueError) as err:
            result["error"] = f"no image: {err!r}"
        except BaseException:
            for left in configs[i:]:
                write_result(args.dir, left.stem, {"error": "the build was stopped"})
            raise
        if "error" in result:
            failed.append(name)
        write_result(args.dir, name, result)
        say(f"build {name}: {result.get('error', 'ok')}")
    return failed


def wait_for_image(directory: Path, name: str, seconds: float) -> dict:
    """The image's own build result, or the reason it cannot be flashed as a RuntimeError."""
    path = directory / f"{name}.result"
    end = time.monotonic() + seconds
    while not path.exists():
        if time.monotonic() >= end:
            raise RuntimeError(f"no build result in {seconds:.0f} s")
        time.sleep(POLL)
    result = json.loads(path.read_text(encoding="utf-8"))
    if "error" in result:
        raise RuntimeError(f"its build failed ({result['error']})")
    check_image(result)
    return result


def check_image(result: dict) -> None:
    if sha256(Path(result["image"])) != result["sha256"]:
        raise RuntimeError("the image changed after its build")


def call(command: list[str], log: Path, timeout: float, what: str) -> None:
    with log.open("ab") as out:
        out.write(f"== {what}\n".encode())
        out.flush()
        with started(command, out) as process:
            try:
                code = process.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                code = "timeout"
    if code != 0:
        raise RuntimeError(f"{what} failed (rc={code}, see {log})")


class WrongBoard(RuntimeError):
    """Ends the chain: every further step would restart a board that is not ours."""


def esptool(port: str, *arguments: str) -> list[str]:
    return [sys.executable, "-m", "esptool", "--port", port, *arguments]


def restart_board(port: str, log: Path) -> None:
    """Out of the bootloader and back into its image, which reading the MAC does on the way out."""
    try:
        call(esptool(port, "read-mac"), log, 60, "restart")
    except RuntimeError as err:
        say(f"{err}; the board on {port} may still be in its bootloader")


def check_board(args: argparse.Namespace, log: Path) -> None:
    """Refuse a port that leads to another board: adapters can share a serial number, and a replug moves ports.
    The right board stays in its bootloader, so the image on it does not run once more."""
    port = args.port
    log.unlink(missing_ok=True)
    args.in_bootloader = True  # also when the read fails or is stopped half way
    call(esptool(port, "--after", "no-reset", "read-mac"), log, 60, "MAC")
    found = re.findall(
        r"mac:\s+(\S+)", log.read_text(encoding="utf-8", errors="replace").lower()
    )
    if args.mac.lower() not in found:
        restart_board(port, log)
        args.in_bootloader = False
        raise WrongBoard(
            f"wrong board on {port}: it has {', '.join(set(found)) or 'none'}, not {args.mac}"
        )


def discard(directory: Path, label: str) -> tuple[Path, Path]:
    """The step's flash log and capture, without an older run's: a step that fails leaves none behind."""
    paths = directory / f"{label}-flash.log", directory / f"{label}.txt"
    for path in paths:
        path.unlink(missing_ok=True)
    return paths


def run_step(
    args: argparse.Namespace,
    erase: bool,
    name: str,
    seconds: int,
    label: str,
    log: Path,
    capture: Path,
) -> None:
    result = wait_for_image(args.dir, name, args.wait)
    # Shows an image from an earlier build, for a chain that started before its own
    say(f"step {label} flashes {result['image']}, built {result['built']}")
    check_board(args, log)
    if erase:
        call(esptool(args.port, "erase-flash"), log, 300, "erase")
        check_board(args, log.with_name(f"board-{label}.log"))  # keeps the erase's log
    upload = [*shlex.split(args.esphome), "upload", result["config"]]
    call([*upload, "--device", args.port], log, 600, "flash")
    args.in_bootloader = False  # the upload ends with a restart
    check_image(
        result
    )  # the upload picks the file itself: another build may have replaced it
    command = [sys.executable, args.capture, args.port, str(seconds), str(capture)]
    call([*command, "--reset"], log, seconds + 60, "capture")
    lines = capture.read_text(encoding="utf-8", errors="replace").splitlines()
    if not any(args.end.search(line) for line in lines):
        raise RuntimeError(f"INCOMPLETE, no line in {capture} matches the end marker")


def run(args: argparse.Namespace) -> list[str]:
    steps = []
    for text in args.steps:
        if not (step := STEP.fullmatch(text)):
            raise SystemExit(
                f"bad step {text!r}: NAME:SECONDS, erase:NAME:SECONDS or over:NAME:SECONDS"
            )
        if step[1] == "over" and not steps:
            raise SystemExit(f"{text!r} has no step before it")
        steps.append((step[1], step[2], int(step[3])))
    # By the real device: two links to one port must not get two locks
    try:
        port = Path(args.port).resolve(strict=True)
    except OSError as err:
        raise SystemExit(f"no such port: {err}") from None
    args.dir.mkdir(parents=True, exist_ok=True)
    board_log = args.dir / f"board-{port.name}.log"
    failed = []
    labels = []
    with locked(LOCKS / f"bench-{port.name}.lock", wait=False):
        try:
            try:
                check_board(args, board_log)
            except RuntimeError as err:
                raise SystemExit(f"{err}; nothing was done") from None
            for how, name, seconds in steps:
                # An image's second step keeps the first one's files: NAME-2
                label, n = name, 1
                while label in labels:
                    n += 1
                    label = f"{name}-{n}"
                labels.append(label)
                paths = discard(args.dir, label)
                try:
                    if how == "over" and labels[-2] in failed:
                        raise RuntimeError(f"skipped, {labels[-2]} before it failed")
                    run_step(args, how == "erase", name, seconds, label, *paths)
                    say(f"step {label} finished")
                except WrongBoard as err:
                    raise SystemExit(
                        f"step {label}: {err}; the chain ends here"
                    ) from None
                except (OSError, RuntimeError) as err:
                    say(f"step {label} FAILED: {err}")
                    failed.append(label)
        finally:
            # A check may have left the board there, and no flash followed
            if args.in_bootloader:
                restart_board(args.port, board_log)
    return failed


def named_tree(text: str) -> tuple[str, Path]:
    name, equals, path = text.partition("=")
    tree = Path(path)
    if not equals or not (tree / "components" / "ratgdo").is_dir():
        raise argparse.ArgumentTypeError(f"{text!r} is not NAME=CHECKOUT")
    return name, tree


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    sub = parser.add_subparsers(dest="command", required=True)
    b = sub.add_parser("build", help="compile images one at a time")
    b.add_argument("dir", type=Path)
    b.add_argument("configs", nargs="+", type=Path)
    b.add_argument("--lock", type=Path, default=LOCKS / "bench-build.lock")
    b.add_argument("--allow-downloads", action="store_true")
    b.add_argument("--has", action="append", default=[], metavar="TEXT")
    b.add_argument(
        "--tree", type=named_tree, action="append", default=[], metavar="NAME=CHECKOUT"
    )
    r = sub.add_parser("run", help="flash and capture images one after another")
    r.add_argument("dir", type=Path)
    r.add_argument("port")
    r.add_argument("steps", nargs="+", metavar="STEP")
    r.add_argument("--mac", required=True, help="of the board that belongs on PORT")
    r.add_argument("--capture", required=True, help="path of serial_capture.py")
    r.add_argument(
        "--end",
        type=re.compile,
        required=True,
        help="the line a finished run logs last",
    )
    r.add_argument("--wait", type=float, default=3600, help="seconds per image")
    for p in (b, r):
        p.add_argument("--esphome", default=f"{shlex.quote(sys.executable)} -m esphome")
    args = parser.parse_args()
    # Unwinds, so stopping the script also stops its compile, flash or capture
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))
    failed = (build if args.command == "build" else run)(args)
    total = len(args.configs if args.command == "build" else args.steps)
    say(
        f"DONE {total - len(failed)} of {total}"
        + "".join(f", {n} FAILED" for n in failed)
    )
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
