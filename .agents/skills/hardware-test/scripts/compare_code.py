"""Compare two ratgdo builds: same machine code and same constant data, apart from addresses.

  compare_code.py BUILD_DIR_A BUILD_DIR_B [--objdump PATH] [--nm PATH]

Every loaded section with contents is compared, and so is its size. Code sections (names ending in
"text") are disassembled; all others are compared as 32-bit words. A value that points into the
firmware's own loaded sections is replaced by what it points at:
  - the sized symbol (from nm) it lands in, as `&name+offset`;
  - otherwise, when it lands on a NUL-terminated printable string (merged literals in .rodata.str*),
    that string, as `&'text'`;
  - otherwise its section and offset, as `&section:.rodata+0x1a4`, so two unnamed targets never
    compare equal (a layout shift then shows up as a difference, which is the safe side).
Every other constant (0x3e8, a float's bit pattern) is compared as it is. The build information
ESPHome embeds (the ESPHOME_BUILD_TIME*, ESPHOME_CONFIG_*HASH and ESPHOME_COMMENT* symbols) is
blanked; a timestamp anywhere else is compared. Log calls carry their source line numbers, so an edit
that adds or removes lines (even comments) changes some immediates; the report says when that is all
that changed.

Exit 0 and "identical" when both match, 1 with a summary when they differ, 2 when a build or the
toolchain cannot be read. Run it per build variant (Sec+2, Sec+1, dry contact, encoder). Identical code
narrows what a refactor needs on a board; it does not replace the board test.
"""

import argparse
import bisect
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
import difflib
from pathlib import Path
import re
import subprocess
import sys
from typing import NoReturn

HEX = re.compile(r"(?<![0-9A-Za-z_])(?:0x)?([0-9a-fA-F]{4,})(?![0-9A-Za-z_])")
INSN = re.compile(
    r"^\s*([0-9a-f]+):(.*)$"
)  # an instruction line: address, then the rest
BUILD_INFO = re.compile(
    r"ESPHOME_(CONFIG_HASH|CONFIG_VERSION_HASH|BUILD_TIME|BUILD_TIME_STR|COMMENT_STR|COMMENT_SIZE)"
)
MOVI = re.compile(r"^\s*movi(?:\.n)?\s+a\d+, (?:0x)?[0-9a-f]+\s*$")
CODE = re.compile(r"text\d*$")
SECTION = "&section:"


def fail(msg: str) -> NoReturn:
    print(msg, file=sys.stderr)
    sys.exit(2)


def run(cmd: list[str]) -> str:
    try:
        result = subprocess.run(cmd, capture_output=True, text=True, check=False)
    except OSError as err:  # the tool is missing or cannot run
        fail(f"{cmd[0]} could not run: {err}")
    if result.returncode != 0 or not result.stdout.strip():
        fail(f"{' '.join(cmd)} failed: {result.stderr.strip()[:300]}")
    return result.stdout


@dataclass
class Section:
    name: str
    address: int
    data: bytes

    @property
    def is_code(self) -> bool:
        return bool(CODE.search(self.name))


@dataclass
class Image:
    """What the comparison needs from one ELF: its loaded sections, sized symbols and blanked ranges."""

    sections: list[Section]
    symbols: list[tuple[int, int, str]]
    blank: list[tuple[int, int]]
    # sections that take RAM but have no file contents (.bss, .noinit): name -> (address, size)
    zeroed: dict[str, tuple[int, int]] = field(default_factory=dict)
    counts: Counter = field(default_factory=Counter)
    _cache: dict = field(default_factory=dict, repr=False)

    def __post_init__(self) -> None:
        self.sections = sorted(self.sections, key=lambda s: s.address)
        self._starts = [s.address for s in self.sections]

    def section_at(self, value: int) -> Section | None:
        i = bisect.bisect_right(self._starts, value) - 1
        if i >= 0:
            section = self.sections[i]
            if value < section.address + max(len(section.data), 1):
                return section
        return None

    def name(self, value: int) -> str | None:
        """What a value points at, or None when it does not point into this firmware."""
        if value not in self._cache:
            self._cache[value] = self._resolve(value)
        found = self._cache[value]
        if found is None:
            return None
        self.counts[found[1]] += 1
        return found[0]

    def _symbol(self, value: int) -> tuple[str, str] | None:
        i = bisect.bisect_right(self.symbols, (value, float("inf"), "")) - 1
        if i >= 0:
            addr, size, sym = self.symbols[i]
            if addr <= value < addr + max(size, 1):
                return f"&{sym}+{value - addr}", "symbol"
        return None

    def _resolve(self, value: int) -> tuple[str, str] | None:
        section = self.section_at(value)
        if section is None:
            # RAM with no file contents (.bss, .noinit): a pointer there is named too, so code that
            # reads another variable at the same address still differs
            for name, (address, size) in self.zeroed.items():
                if address <= value < address + max(size, 1):
                    return self._symbol(value) or (
                        f"{SECTION}{name}+{value - address:#x}",
                        "section",
                    )
            return None
        if found := self._symbol(value):
            return found
        offset = value - section.address
        end = section.data.find(b"\0", offset)
        text = section.data[offset:end] if end > offset else b""
        if text and all(32 <= c < 127 or c in (9, 10, 13) for c in text):
            return "&" + repr(text.decode()), "string"
        return f"{SECTION}{section.name}+{offset:#x}", "section"

    def blanked(self, address: int) -> bool:
        return any(lo <= address < hi for lo, hi in self.blank)


def find_elf(build: Path) -> Path:
    elfs = sorted(build.rglob("firmware.elf"))
    if not elfs:  # ESP-IDF builds name the ELF after the device: build/<name>.elf
        elfs = sorted(
            e
            for e in build.rglob("build/*.elf")
            if not e.name.startswith(("bootloader", "partition"))
        )
    if not elfs:
        fail(f"no firmware.elf under {build}")
    if len(elfs) > 1:
        fail(
            f"more than one firmware.elf under {build}; pass the build directory of one: "
            + ", ".join(map(str, elfs))
        )
    return elfs[0]


def find_objdump(build: Path, override: str | None) -> str:
    if override:
        return override
    for cc_json in build.rglob("compile_commands.json"):
        match = re.search(
            r"[^'\" ]*-elf-g(?:cc|\+\+)", cc_json.read_text(encoding="utf-8")
        )
        if match:
            candidate = re.sub(r"-g(?:cc|\+\+)$", "-objdump", match.group(0))
            if Path(candidate).exists():
                return candidate
    fail("objdump not found next to the build's compiler; pass --objdump")


def nm_path(objdump: str, override: str | None = None) -> str:
    """nm from the same toolchain as objdump, or the --nm given."""
    if override:
        return override
    nm = re.sub(r"objdump(\.exe)?$", r"nm\1", objdump)
    if nm == objdump:
        fail(f"cannot tell the nm next to {objdump}; pass --nm")
    return nm


def load_image(objdump: str, elf: Path, nm: str | None = None) -> Image:
    """The ELF's loaded sections with contents (read straight from the file), and its sized symbols."""
    nm = nm_path(objdump, nm)
    blob = elf.read_bytes()
    lines = run([objdump, "-h", str(elf)]).splitlines()
    sections, zeroed = [], {}
    for i, line in enumerate(lines):
        parts = line.split()
        if len(parts) < 7 or not parts[0].isdigit():
            continue
        name, size = parts[1], int(parts[2], 16)
        vma, offset = int(parts[3], 16), int(parts[5], 16)
        flags = lines[i + 1] if i + 1 < len(lines) else ""
        if vma and "ALLOC" in flags and "CONTENTS" not in flags:
            zeroed[name] = (vma, size)
            continue
        if (
            not vma
            or "LOAD" not in flags
            or "CONTENTS" not in flags
            or name.startswith((".xt", ".debug", ".comment"))
        ):
            continue
        content = blob[offset : offset + size]
        if len(content) != size:
            fail(f"{elf} holds {len(content)} bytes of {name}, objdump says {size}")
        sections.append(Section(name, vma, content))
    if not any(s.is_code for s in sections):
        fail(f"no code sections in {elf}")
    symbols, blank = [], []
    for line in run([nm, "-S", "-C", str(elf)]).splitlines():
        parts = line.split(maxsplit=3)
        if (
            len(parts) == 4
            and re.fullmatch(r"[0-9a-f]+", parts[0])
            and re.fullmatch(r"[0-9a-f]+", parts[1])
        ):
            addr, size = int(parts[0], 16), int(parts[1], 16)
            symbols.append((addr, size, parts[3]))
            if BUILD_INFO.search(parts[3]):
                blank.append((addr, addr + size))
    if not symbols:
        # Without symbols every pointer is named by section offset and the build info is not blanked
        fail(f"{nm} listed no sized symbols in {elf}")
    return Image(sections, number_duplicates(symbols), blank, zeroed)


def number_duplicates(
    symbols: list[tuple[int, int, str]],
) -> list[tuple[int, int, str]]:
    """Sorted symbols; a name used more than once (static TAG, local lambdas) gets #1, #2... by address.

    Without this, a pointer to one file's static and a pointer to another file's static of the same
    name would read the same.
    """
    symbols = sorted(symbols)
    counts = Counter(name for _, _, name in symbols)
    seen: Counter = Counter()
    out = []
    for addr, size, name in symbols:
        if counts[name] > 1:
            seen[name] += 1
            name = f"{name}#{seen[name]}"
        out.append((addr, size, name))
    return out


def code_lines(objdump: str, elf: Path, *, image: Image) -> list[str]:
    # -z: objdump otherwise folds runs of zero bytes into "...", hiding a zero tail of another length
    cmd = [objdump, "-d", "-z", "--no-show-raw-insn"]
    for section in image.sections:
        if section.is_code:
            cmd += ["-j", section.name]

    def name_it(m: re.Match) -> str:
        return image.name(int(m.group(1), 16)) or m.group(0)

    out = []
    for line in run([*cmd, str(elf)]).splitlines():
        if not line.strip() or "file format" in line:
            continue
        if insn := INSN.match(line):
            if image.blanked(int(insn.group(1), 16)):
                continue
            line = insn.group(2)  # without the instruction address
        out.append(HEX.sub(name_it, line))
    return out


def data_words(section: Section, *, image: Image) -> list[str]:
    """The section as 32-bit words; a word that points into the firmware is replaced by what it points at.

    A short last chunk keeps its length, so b"ABC" and b"ABC\\0" differ.
    """
    raw = bytearray(section.data)
    for lo, hi in image.blank:
        lo, hi = max(lo - section.address, 0), min(hi - section.address, len(raw))
        if lo < hi:
            raw[lo:hi] = b"\0" * (hi - lo)
    whole = len(raw) - len(raw) % 4
    words = [
        image.name(value) or f"{value:x}"
        for value in (
            int.from_bytes(raw[i : i + 4], "little") for i in range(0, whole, 4)
        )
    ]
    if whole < len(raw):
        tail = raw[whole:]
        words.append(f"{tail.hex()}/{len(tail)}")
    return words


def diff_lines(lines_a: list[str], lines_b: list[str]) -> str:
    """The changed-line count and the first lines of a unified diff; the common ends are trimmed first."""
    limit = min(len(lines_a), len(lines_b))
    start = 0
    while start < limit and lines_a[start] == lines_b[start]:
        start += 1
    end = 0
    while end < limit - start and lines_a[-1 - end] == lines_b[-1 - end]:
        end += 1
    mid_a = lines_a[start : len(lines_a) - end]
    mid_b = lines_b[start : len(lines_b) - end]
    diff = list(difflib.unified_diff(mid_a, mid_b, lineterm="", n=1))
    changed = sum(
        1 for line in diff if line[:1] in "+-" and line[:3] not in ("+++", "---")
    )
    note = ""
    if len(mid_a) == len(mid_b) and all(
        MOVI.match(a) and MOVI.match(b)
        for a, b in zip(mid_a, mid_b, strict=True)
        if a != b
    ):
        note = (
            " (only movi immediates differ: log line numbers moving after an edit look like this,"
            " but so does a changed constant; check each value against the source)"
        )
    return f"code: {changed} changed lines{note}\n" + "\n".join(diff[:40])


def zeroed_differences(image_a: Image, image_b: Image) -> list[str]:
    """RAM with no file contents: section sizes, and the sizes of the symbols that live there."""
    out = []
    if sorted(image_a.zeroed) != sorted(image_b.zeroed):
        out.append(
            f"zeroed section lists differ: {sorted(image_a.zeroed)} vs {sorted(image_b.zeroed)}"
        )

    def sized(image: Image) -> dict[str, int]:
        ranges = list(image.zeroed.values())
        return {
            name: size
            for addr, size, name in image.symbols
            if any(lo <= addr < lo + n for lo, n in ranges)
        }

    for name, (_, size) in sorted(image_a.zeroed.items()):
        if name in image_b.zeroed and image_b.zeroed[name][1] != size:
            out.append(f"size {name}: {size} vs {image_b.zeroed[name][1]} bytes")
    a, b = sized(image_a), sized(image_b)
    if changed := sorted(n for n in a.keys() | b.keys() if a.get(n) != b.get(n)):
        detail = "; ".join(f"{n}: {a.get(n)} -> {b.get(n)}" for n in changed[:5])
        out.append(f"zeroed RAM symbols: {len(changed)} differ ({detail})")
    return out


def compare(objdump: str, elf_a: Path, elf_b: Path, nm: str | None = None) -> list[str]:
    def side(elf: Path) -> tuple[Image, list[str]]:
        image = load_image(objdump, elf, nm)
        return image, code_lines(objdump, elf, image=image)

    with ThreadPoolExecutor(2) as pool:  # the two builds' objdump runs overlap
        (image_a, lines_a), (image_b, lines_b) = pool.map(side, (elf_a, elf_b))
    differences = []
    names_a = [s.name for s in image_a.sections]
    names_b = [s.name for s in image_b.sections]
    if names_a != names_b:
        differences.append(f"section lists differ: {names_a} vs {names_b}")
    if lines_a != lines_b:
        differences.append(diff_lines(lines_a, lines_b))
    by_name_b = {s.name: s for s in image_b.sections}
    for section in image_a.sections:
        other = by_name_b.get(section.name)
        if other is None:
            continue
        if len(section.data) != len(other.data):
            differences.append(
                f"size {section.name}: {len(section.data)} vs {len(other.data)} bytes"
            )
        if section.is_code:
            continue
        a = data_words(section, image=image_a)
        b = data_words(other, image=image_b)
        if a != b:
            changed = [
                (i, x, y) for i, (x, y) in enumerate(zip(a, b, strict=False)) if x != y
            ]
            detail = "; ".join(f"word {i}: {x} -> {y}" for i, x, y in changed[:5])
            differences.append(
                f"data {section.name}: {len(a)} vs {len(b)} words, {len(changed)} differ ({detail})"
            )
    differences += zeroed_differences(image_a, image_b)
    for label, image in (("A", image_a), ("B", image_b)):
        c = image.counts
        print(
            f"{label}: pointers named by symbol {c['symbol']}, by string {c['string']},"
            f" by section and offset only {c['section']}"
        )
    print(
        f"compared: {', '.join(names_a)}; RAM sizes of {', '.join(sorted(image_a.zeroed)) or 'no zeroed sections'}"
    )
    return differences


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("build_a", type=Path)
    parser.add_argument("build_b", type=Path)
    parser.add_argument("--objdump")
    parser.add_argument(
        "--nm", help="nm of the same toolchain, when its path does not follow objdump's"
    )
    args = parser.parse_args()
    elf_a, elf_b = find_elf(args.build_a), find_elf(args.build_b)
    print(f"A: {elf_a}\nB: {elf_b}")
    objdump = find_objdump(args.build_a, args.objdump)
    differences = compare(objdump, elf_a, elf_b, nm_path(objdump, args.nm))
    if differences:
        print("different")
        print("\n".join(differences))
        sys.exit(1)
    print("identical")


if __name__ == "__main__":
    main()
