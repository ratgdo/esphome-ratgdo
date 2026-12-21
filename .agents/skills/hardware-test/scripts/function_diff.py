"""Which functions of the ratgdo component differ between two builds, from its object files.

  function_diff.py BUILD_DIR_A BUILD_DIR_B [--moved OLD=NEW ...] [--show TEXT] [--objdump PATH]

compare_code.py answers "is the firmware the same"; once one function grows, every address behind it
moves and its diff stops helping. Object files still name what each instruction points at, so this
compares function by function and lists each one that differs:
  constants  only `movi` immediates differ: usually log line numbers, but check each value
  code       anything else, with the number of changed lines
  only A/B   the function exists in one build only (inlined, removed, new, or moved)
--moved renames a mangled name (or a part of one) in A before comparing, to pair a function that moved
to another class with its old copy; without it both show up as "only". --show prints the diff of every
function whose name contains TEXT.

Exit 0 when nothing differs, 1 when something does, 2 when a build or the toolchain cannot be read.
Not covered: strings and other constant data (run compare_code.py too).
"""

import argparse
import difflib
from pathlib import Path
import re
import sys

from compare_code import MOVI, fail, find_objdump, run

LABEL = re.compile(r"^[0-9a-f]+ <(?:\.literal\.)?(.+?)(?:-0x[0-9a-f]+)?>:$")
ADDRESS = re.compile(r"^\s*[0-9a-f]+:\s*")
# ESP8266 flash strings are named after their source line (.irom0.pstr.ratgdo.cpp.152.7): drop the line
SOURCE_LINE = re.compile(r"(\.(?:cpp|h))(?:\.\d+)+")


def component_objects(build: Path) -> dict[str, Path]:
    """The component's object files by source path (cover/ratgdo_cover.cpp), whatever the build layout."""
    out: dict[str, Path] = {}
    for obj in sorted(build.rglob("*.cpp.o*")):
        path = obj.as_posix()
        if "/components/ratgdo/" not in path or obj.suffix not in (".o", ".obj"):
            continue
        name = path.rsplit("/components/ratgdo/", 1)[1].rsplit(".", 1)[0]
        if name in out:
            fail(
                f"{name} was built twice under {build}; pass the directory of one build"
            )
        out[name] = obj
    if not out:
        fail(f"no ratgdo object files under {build}")
    return out


def parse(text: str, moved: list[tuple[str, str]] = ()) -> dict[str, list[str]]:
    """objdump -d -r output as function -> lines, without addresses. A literal pool in front of a
    function (labelled `name-0x..` on ESP8266, `.literal.name` on ESP32) counts as part of it."""
    for old, new in moved:
        text = text.replace(old, new)
    text = SOURCE_LINE.sub(r"\1", text)
    functions: dict[str, list[str]] = {}
    current = None
    for line in text.splitlines():
        if label := LABEL.match(line):
            current = functions.setdefault(label.group(1), [])
        elif line.startswith("Disassembly of section"):
            current = None
        elif current is not None and line.strip():
            current.append(ADDRESS.sub("", line))
    return functions


def changes(a: list[str], b: list[str]) -> list[str]:
    diff = list(difflib.unified_diff(a, b, lineterm="", n=0))[2:]
    return [line for line in diff if not line.startswith("@@")]


def kind(diff: list[str]) -> str:
    if all(MOVI.match(line[1:]) for line in diff):
        # the same registers in the same order: only the immediates may differ
        old, new = (
            [line[1:].rsplit(",", 1)[0] for line in diff if line[0] == sign]
            for sign in "-+"
        )
        if old == new:
            return "constants"
    return f"code ({len(diff)} lines)"


def functions(
    objdump: str, build: Path, moved: list[tuple[str, str]] = ()
) -> dict[tuple[str, str], list[str]]:
    out = {}
    for name, obj in component_objects(build).items():
        # -z: without it a run of zeros is folded into "..." whatever its length
        text = run([objdump, "-d", "-r", "-z", "--no-show-raw-insn", str(obj)])
        for function, lines in parse(text, moved).items():
            out[name, function] = lines
    return out


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("build_a", type=Path)
    parser.add_argument("build_b", type=Path)
    parser.add_argument("--moved", action="append", default=[], metavar="OLD=NEW")
    parser.add_argument("--show", metavar="TEXT")
    parser.add_argument("--objdump")
    args = parser.parse_args()
    moved = [tuple(m.split("=", 1)) for m in args.moved]
    if any(len(m) != 2 or not all(m) for m in moved):
        parser.error("--moved needs OLD=NEW")
    objdump = find_objdump(args.build_a, args.objdump)
    a = functions(objdump, args.build_a, moved)
    b = functions(objdump, args.build_b)
    different = 0
    for key in sorted(a.keys() | b.keys()):
        if a.get(key) == b.get(key):
            continue
        different += 1
        if key not in a or key not in b:
            what, diff = f"only {'B' if key not in a else 'A'}", []
        else:
            diff = changes(a[key], b[key])
            what = kind(diff)
        print(f"{what:16} {key[0]}: {key[1]}")
        if args.show and args.show in key[1]:
            print("\n".join(f"    {line}" for line in diff))
    print(f"{len(a.keys() | b.keys())} functions, {different} differ")
    sys.exit(1 if different else 0)


if __name__ == "__main__":
    main()
