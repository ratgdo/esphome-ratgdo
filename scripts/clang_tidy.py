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
import subprocess
import sys

from esphome.build_helpers.idedata import get_toolchain_includes, parse_entry

PROJECT_ROOT = Path(__file__).resolve().parent.parent
COMPONENT = Path("components/ratgdo")

# Where the ESP8266 and the ESP-IDF build put it, inside the build directory
COMPILE_COMMANDS = (".pioenvs/*/compile_commands.json", "build/compile_commands.json")

# Of GCC's -f and -m flags only these change what the code means; clang does not know many of
# the others, and none of them matters without generating code
LANGUAGE_FLAGS = frozenset({"-fno-exceptions", "-fexceptions", "-fno-rtti", "-frtti"})

# The toolchain headers need GCC's Xtensa core, which clang does not have. As ESPHome does,
# compile for 32-bit x86 and pretend to be Xtensa.
XTENSA_FLAGS = (
    "--target=i386-unknown-linux-gnu",
    "-U__i386__",
    "-D__XTENSA__",
    "-D__XTENSA_EL__",
    "-D_LIBC",
)

# From ESPHome's script/clang-tidy
CLANG_FLAGS = (
    "-nostdinc",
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


def clang_flags(entry: dict[str, str], source_dir: Path) -> list[str]:
    """Turn a GCC compile command into the flags for clang."""
    compiler, defines, includes, gcc_flags = parse_entry(entry)
    flags = [flag for flag in gcc_flags if flag in LANGUAGE_FLAGS]
    flags += [
        flag
        for flag in gcc_flags
        if flag.startswith(("-U", "-W")) and not flag.startswith(("-Werror", "-Wl,"))
    ]
    flags += [f"-D{define}" for define in defines]
    own = [path for path in includes if Path(path).resolve().is_relative_to(source_dir)]
    system = [path for path in includes if path not in own]
    # clang reports nothing in the headers it finds through -isystem
    flags += [flag for path in own for flag in ("-I", path)]
    for path in get_toolchain_includes(compiler) + system:
        flags += ["-isystem", path]
    return [*XTENSA_FLAGS, *CLANG_FLAGS, *flags]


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
    entries = [
        entry
        for entry in json.loads(
            find_compile_commands(options.build_dir).read_text(encoding="utf-8")
        )
        if Path(entry["file"]).resolve().is_relative_to(component_dir)
    ]
    if not entries:
        sys.exit(f"The build in {options.build_dir} has no ratgdo sources")
    sources = [Path(entry["file"]).resolve() for entry in entries]
    # A build compiles all files of the component with the same flags
    flags = clang_flags(entries[0], source_dir)

    def check(source: Path) -> subprocess.CompletedProcess[str]:
        return subprocess.run(
            [
                "clang-tidy",
                "--quiet",
                f"--config-file={PROJECT_ROOT / '.clang-tidy'}",
                f"--header-filter={re.escape(str(component_dir))}/.*",
                str(source),
                "--",
                *flags,
            ],
            capture_output=True,
            text=True,
            check=False,
        )

    failed = 0
    seen: set[str] = set()
    with ThreadPoolExecutor(options.jobs) as pool:
        for source, result in zip(sources, pool.map(check, sources), strict=True):
            name = COMPONENT / source.relative_to(component_dir)
            if not result.returncode:
                print(f"ok {name}")
                continue
            failed += 1
            print(f"FAILED ({result.returncode}) {name}")
            # A header is checked with every file that includes it; show its findings once
            for finding in findings(result.stdout, component_dir):
                if finding not in seen:
                    seen.add(finding)
                    print(finding, end="")
            print(result.stderr, end="")  # says why, if clang-tidy itself failed
    print(f"{failed} of {len(sources)} files failed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
