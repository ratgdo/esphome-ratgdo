"""Which functions of the ratgdo component differ between two builds, from its object files.

  function_diff.py BUILD_DIR_A BUILD_DIR_B [--moved OLD=NEW ...] [--show TEXT] [--objdump PATH]

compare_code.py answers "is the firmware the same"; once one function grows, every address behind it
moves and its diff stops helping. Object files still name what each instruction points at, so this
compares function by function and lists each one that differs:
  constants  only `movi` immediates differ: usually log line numbers, but check each value
  offsets    also load and store offsets, listed as shifts: a class member moved. Check that each shift
             matches the layout change; one that does not reads another member
  code       anything else, with the number of changed lines
  only A/B   the function exists in one build only (inlined, removed, new, or moved); --show prints it whole
A function whose code moved to another source file is compared with its old copy, and its line names both.
--moved renames a mangled name (or a part of one) in A before comparing, to pair a function that moved
to another class with its old copy; without it both show up as "only". --show prints the diff of every
function whose name contains TEXT.

Exit 0 when nothing differs, 1 when something does, 2 when a build or the toolchain cannot be read.
ESP8266 flash strings are compared by content where a function uses them. Not covered: other strings and
constant data (run compare_code.py too).
"""

import argparse
from collections.abc import Mapping, Sequence
import difflib
from pathlib import Path
import re
import sys
from types import MappingProxyType

from compare_code import MOVI, fail, find_objdump, run

# A load or store as (instruction with registers, offset); `l32i.n` only reaches small offsets
OFFSET = re.compile(r"^\s*([ls](?:8|16|32)[a-z]*)(?:\.n)?\s+(a\d+, a\d+), (\d+)\s*$")
LABEL = re.compile(r"^[0-9a-f]+ <(?:\.literal\.)?(.+?)(?:-0x[0-9a-f]+)?>:$")
ADDRESS = re.compile(r"^\s*[0-9a-f]+:\s*")
# An ESP8266 flash string has its own section, named after its source line (.irom0.pstr.ratgdo.cpp.152.7)
FLASH_STRING = re.compile(r"\.irom0\.pstr\.[\w.]+")
SECTION = re.compile(r"^Contents of section (\S+):$")
HEX_LINE = re.compile(r"^ [0-9a-f]+ ((?:[0-9a-f]{2,8} ){1,4})")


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


def flash_strings(text: str) -> dict[str, str]:
    """objdump -s output as flash string section -> its content, which replaces the name in the diff."""
    data: dict[str, str] = {}
    section = None
    for line in text.splitlines():
        if header := SECTION.match(line):
            section = header.group(1)
        elif (
            section
            and FLASH_STRING.fullmatch(section)
            and (row := HEX_LINE.match(line))
        ):
            data[section] = data.get(section, "") + row.group(1).replace(" ", "")
    return {
        name: repr(bytes.fromhex(content).rstrip(b"\0"))
        for name, content in data.items()
    }


def parse(
    text: str,
    moved: Sequence[tuple[str, str]] = (),
    strings: Mapping[str, str] = MappingProxyType({}),
) -> dict[str, list[str]]:
    """objdump -d -r output as function -> lines, without addresses. A literal pool in front of a
    function (labelled `name-0x..` on ESP8266, `.literal.name` on ESP32) counts as part of it."""
    for old, new in moved:
        text = text.replace(old, new)
    text = FLASH_STRING.sub(lambda m: strings.get(m.group(), m.group()), text)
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


def same_but_immediate(a: str, b: str) -> bool:
    return a == b or bool(
        MOVI.match(a) and MOVI.match(b) and a.rsplit(",", 1)[0] == b.rsplit(",", 1)[0]
    )


def offset_shift(a: str, b: str) -> int | None:
    """How far the offset moved between two loads or stores that are otherwise the same."""
    x, y = OFFSET.match(a), OFFSET.match(b)
    if not (x and y) or x.group(1, 2) != y.group(1, 2):
        return None
    return int(y.group(3)) - int(x.group(3))


def kind(a: list[str], b: list[str]) -> str:
    # Position by position, so a load that moved across a call is not a constant
    if len(a) == len(b):
        rest = [
            (x, y) for x, y in zip(a, b, strict=True) if not same_but_immediate(x, y)
        ]
        if not rest:
            return "constants"
        shifts = {offset_shift(x, y) for x, y in rest}
        if None not in shifts:
            return f"offsets ({', '.join(f'{n:+d}' for n in sorted(shifts))})"
    return f"code ({len(changes(a, b))} lines)"


def functions(
    objdump: str, build: Path, moved: Sequence[tuple[str, str]] = ()
) -> dict[tuple[str, str], list[str]]:
    out = {}
    for name, obj in component_objects(build).items():
        # -z: without it a run of zeros is folded into "..." whatever its length
        text = run([objdump, "-d", "-r", "-z", "--no-show-raw-insn", str(obj)])
        strings = {}
        if FLASH_STRING.search(text):
            strings = flash_strings(run([objdump, "-s", str(obj)]))
        for function, lines in parse(text, moved, strings).items():
            out[name, function] = lines
    return out


def pair_moved_files(a: dict, b: dict) -> dict[tuple[str, str], tuple[str, str]]:
    """Functions in one source file of A and another of B, as A's key -> B's key; ambiguous ones stay out."""

    def by_name(keys) -> dict[str, list[tuple[str, str]]]:
        out: dict[str, list[tuple[str, str]]] = {}
        for key in keys:
            out.setdefault(key[1], []).append(key)
        return out

    only_a, only_b = by_name(a.keys() - b.keys()), by_name(b.keys() - a.keys())
    return {
        keys[0]: only_b[name][0]
        for name, keys in only_a.items()
        if len(keys) == 1 and len(only_b.get(name, [])) == 1
    }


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
    moved_files = pair_moved_files(a, b)
    came_from = {new: old[0] for old, new in moved_files.items()}
    a = {moved_files.get(key, key): lines for key, lines in a.items()}
    different = 0
    for key in sorted(a.keys() | b.keys()):
        if a.get(key) == b.get(key):
            continue
        different += 1
        if key not in a or key not in b:
            what = f"only {'B' if key not in a else 'A'}"
        else:
            what = kind(a[key], b[key])
        where = f"{came_from[key]} -> {key[0]}" if key in came_from else key[0]
        print(f"{what:16} {where}: {key[1]}")
        if args.show and args.show in key[1]:
            for line in changes(a.get(key, []), b.get(key, [])):
                print(f"    {line}")
    note = f", {len(came_from)} moved to another source file" if came_from else ""
    print(f"{len(a.keys() | b.keys())} functions, {different} differ{note}")
    sys.exit(1 if different else 0)


if __name__ == "__main__":
    main()
