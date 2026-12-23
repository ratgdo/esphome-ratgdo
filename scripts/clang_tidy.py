#!/usr/bin/env python3
"""Run clang-tidy on the ratgdo component as one board's firmware compiles it.

Which code exists depends on the board: the protocol, the encoder and the entities all
select it at compile time. So the checks run on a finished ESPHome build, with the defines
and flags of that build, and CI repeats them for a board of each kind.

    esphome compile v25iboard.yaml
    python3 scripts/clang_tidy.py .esphome/build/ratgdov25i
"""

from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys

PROJECT_ROOT = Path(__file__).resolve().parent.parent
COMPONENT = Path("components/ratgdo")

# Where the ESP8266 and the ESP-IDF build put it, inside the build directory
COMPILE_COMMANDS = (".pioenvs/*/compile_commands.json", "build/compile_commands.json")

# GCC flags clang does not know
GCC_ONLY_FLAGS = frozenset(
    {
        "-fipa-pta",
        "-fno-jump-tables",
        "-fno-shrink-wrap",
        "-fno-tree-switch-conversion",
        "-free",
        "-freorder-blocks",
        "-fstrict-volatile-bitfields",
        "-mdisable-hardware-atomics",
        "-mfix-esp32-psram-cache-issue",
        "-mfix-esp32-psram-cache-strategy=memw",
        "-mlongcalls",
        "-mno-target-align",
        "-mtext-section-literals",
    }
)

# The toolchain headers need GCC's Xtensa core, which clang does not have. As ESPHome does,
# compile for 32-bit x86 and pretend to be Xtensa.
XTENSA_FLAGS = (
    "--target=i386-unknown-linux-gnu",
    "-U__i386__",
    "-U__x86_64__",
    "-D__XTENSA__",
    "-D__XTENSA_EL__",
    "-D_LIBC",
)

CLANG_FLAGS = (
    "-nostdinc",
    "-nostdinc++",
    "-std=gnu++20",
    "-fno-cxx-modules",
    "-Qunused-arguments",
    "-DCLANG_TIDY",
    "-D_GLIBCXX_HAVE_TLS",
    "-Ddeprecated(x)=",
    # pgmspace.h uses GNU extensions clang does not support
    "-D_PGMSPACE_H_",
    "-Dpgm_read_byte(s)=(*(const uint8_t *)(s))",
    "-Dpgm_read_byte_near(s)=(*(const uint8_t *)(s))",
    "-Dpgm_read_word(s)=(*(const uint16_t *)(s))",
    "-Dpgm_read_dword(s)=(*(const uint32_t *)(s))",
    "-Dpgm_read_ptr(s)=(*(const void *const *)(s))",
    "-DPROGMEM=",
    "-DPGM_P=const char *",
    "-DPSTR(s)=(s)",
    "-DPSTRN(s, n)=(s)",
)


def compiler_and_flags(entry: dict[str, str]) -> tuple[str, list[str]]:
    """Split a compile command into the compiler and its arguments, without ccache."""
    args: list[str] = []
    for arg in shlex.split(entry["command"]):
        if arg.startswith("@"):  # a file with more arguments
            args += shlex.split((Path(entry["directory"]) / arg[1:]).read_text())
        else:
            args.append(arg)
    start = next(i for i, arg in enumerate(args) if Path(arg).name.endswith("g++"))
    return args[start], args[start + 1 :]


def clang_flags(args: list[str], source_dir: Path, toolchain: list[str]) -> list[str]:
    """Turn the arguments of a GCC compile command into ones for clang."""
    flags: list[str] = []
    own: list[str] = []
    system: list[str] = []
    rest = iter(args)
    for arg in rest:
        if arg in ("-c", "-o", "-MF", "-MT", "-MQ"):
            next(rest)
        elif arg in ("-I", "-isystem"):
            system.append(next(rest))
        elif arg.startswith("-I"):
            path = arg[2:]
            inside = Path(path).resolve().is_relative_to(source_dir.resolve())
            (own if inside else system).append(path)
        elif arg == "-include":
            header = next(rest)
            if "pch" not in Path(header).name:  # GCC's precompiled header
                flags += [arg, header]
        elif arg not in GCC_ONLY_FLAGS and not arg.startswith(
            ("-M", "-Werror", "-std=", "-mtune=", "-Wl,", "-Winvalid-pch")
        ):
            flags.append(arg)
    includes = [flag for path in own for flag in ("-I", path)]
    includes += [flag for path in toolchain + system for flag in ("-isystem", path)]
    return [*XTENSA_FLAGS, *flags, *CLANG_FLAGS, *includes]


def toolchain_includes(compiler: str) -> list[str]:
    """Ask GCC for the directories of its own headers, which clang has to be told."""
    result = subprocess.run(
        [compiler, "-E", "-x", "c++", "-v", os.devnull],
        capture_output=True,
        text=True,
        check=True,
    )
    listing = re.search(
        r"#include <\.\.\.> search starts here:\n(.*?)End of search list",
        result.stderr,
        re.DOTALL,
    )
    return [line.strip() for line in listing[1].splitlines()]


def findings(output: str, component_dir: Path) -> list[str]:
    """Split clang-tidy's output into findings, with the paths of this repository."""
    text = output.replace(str(component_dir), str(COMPONENT))
    text = re.sub(r"\w+/\.\./", "", text)  # cover/../ratgdo.h
    return re.split(r"^(?=\S.*: error: |error: )", text, flags=re.MULTILINE)


def find_compile_commands(build_dir: Path) -> Path:
    """Find the compile commands of a finished build."""
    for pattern in COMPILE_COMMANDS:
        if found := next(build_dir.glob(pattern), None):
            return found
    sys.exit(f"No compile_commands.json in {build_dir}; compile the board first")


def main() -> int:
    """Check every source file of the component that the build compiled."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "build_dir", type=Path, help="for example .esphome/build/<name>"
    )
    parser.add_argument("-j", "--jobs", type=int, default=os.cpu_count() or 1)
    options = parser.parse_args()

    source_dir = options.build_dir.resolve() / "src"
    component_dir = source_dir / "esphome" / COMPONENT
    commands = {
        Path(entry["file"]).resolve(): entry
        for entry in json.loads(find_compile_commands(options.build_dir).read_text())
        if Path(entry["file"]).resolve().is_relative_to(component_dir)
    }
    if not commands:
        sys.exit(f"The build in {options.build_dir} has no ratgdo sources")
    compiler, _ = compiler_and_flags(next(iter(commands.values())))
    toolchain = toolchain_includes(compiler)

    def check(source: Path) -> tuple[int, str]:
        _, args = compiler_and_flags(commands[source])
        result = subprocess.run(
            [
                "clang-tidy",
                "--quiet",
                f"--config-file={PROJECT_ROOT / '.clang-tidy'}",
                f"--header-filter={re.escape(str(component_dir))}/.*",
                str(source),
                "--",
                *clang_flags(args, source_dir, toolchain),
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        return result.returncode, result.stdout or result.stderr

    failed = 0
    seen: set[str] = set()
    with ThreadPoolExecutor(options.jobs) as pool:
        for source, (code, output) in zip(commands, pool.map(check, commands)):
            name = COMPONENT / source.relative_to(component_dir)
            print(f"{'FAILED' if code else 'ok':6} {name}")
            failed += code != 0
            # A header is checked with every file that includes it; show its findings once
            for finding in findings(output, component_dir) if code else ():
                if finding not in seen:
                    seen.add(finding)
                    print(finding, end="")
    print(f"{failed} of {len(commands)} files failed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
