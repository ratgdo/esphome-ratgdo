"""Compare two ratgdo builds: same machine code and same constant data, apart from addresses.

  compare_code.py BUILD_DIR_A BUILD_DIR_B [--objdump PATH]
  compare_code.py --self-test

Every loaded section with contents is compared. Code sections (names ending in "text") are
disassembled; all others are compared as 32-bit words. A value that points into the firmware's own
loaded sections is replaced by what it points at:
  - the sized symbol (from nm) it lands in, as `&name+offset`;
  - otherwise, when it lands on a NUL-terminated printable string (merged literals in .rodata.str*),
    that string, as `&'text'`;
  - otherwise its section and offset, as `&section:.rodata+0x1a4`, so two unnamed targets never
    compare equal (a layout shift then shows up as a difference, which is the safe side).
Every other constant (0x3e8, a float's bit pattern) is compared as it is. The build information
ESPHome embeds (the ESPHOME_BUILD_TIME*, ESPHOME_CONFIG_*HASH and ESPHOME_COMMENT* symbols) is
blanked; a timestamp anywhere else is compared. Each data section's byte length is compared too. Log calls carry their source
line numbers, so an edit that adds or removes lines (even comments) changes some immediates; the report
says when that is all that changed.

Exit 0 and "identical" when both match, 1 with a summary when they differ, 2 when a build or the
toolchain cannot be read. Run it per build variant (Sec+2, Sec+1, dry contact, encoder). Identical code
narrows what a refactor needs on a board; it does not replace the board test.
"""

import argparse
import bisect
from dataclasses import dataclass, field
import difflib
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

HEX = re.compile(r"(?<![0-9A-Za-z_])(?:0x)?([0-9a-fA-F]{4,})(?![0-9A-Za-z_])")
BUILD_INFO = re.compile(
    r"ESPHOME_(CONFIG_HASH|CONFIG_VERSION_HASH|BUILD_TIME|BUILD_TIME_STR|COMMENT_STR|COMMENT_SIZE)"
)
MOVI = re.compile(r"^\s*movi(?:\.n)?\s+a\d+, (?:0x)?[0-9a-f]+\s*$")
SECTION = "&section:"


def fail(msg: str) -> None:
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


@dataclass
class Image:
    """What the comparison needs from one ELF: its loaded sections, sized symbols and blanked ranges."""

    sections: list[Section]
    symbols: list[tuple[int, int, str]]
    blank: list[tuple[int, int]]
    counts: dict[str, int] = field(
        default_factory=lambda: {"symbol": 0, "string": 0, "section": 0}
    )

    def section_at(self, value: int) -> Section | None:
        for section in self.sections:
            if section.address <= value < section.address + max(len(section.data), 1):
                return section
        return None

    def name(self, value: int) -> str | None:
        """What a value points at, or None when it does not point into this firmware."""
        section = self.section_at(value)
        if section is None:
            return None
        i = bisect.bisect_right(self.symbols, (value, float("inf"), "")) - 1
        if i >= 0:
            addr, size, sym = self.symbols[i]
            if addr <= value < addr + max(size, 1):
                self.counts["symbol"] += 1
                return f"&{sym}+{value - addr}"
        offset = value - section.address
        end = section.data.find(b"\0", offset)
        text = section.data[offset:end] if end > offset else b""
        if text and all(32 <= c < 127 or c in (9, 10, 13) for c in text):
            self.counts["string"] += 1
            return "&" + repr(text.decode())
        self.counts["section"] += 1
        return f"{SECTION}{section.name}+{offset:#x}"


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
        match = re.search(r"[^'\" ]*-elf-g(?:cc|\+\+)", cc_json.read_text())
        if match:
            candidate = re.sub(r"-g(?:cc|\+\+)$", "-objdump", match.group(0))
            if Path(candidate).exists():
                return candidate
    fail("objdump not found next to the build's compiler; pass --objdump")
    return ""


def load_image(
    objdump: str, elf: Path, tmp: Path
) -> tuple[Image, list[str], list[str]]:
    """The ELF's loaded sections with contents, its sized symbols, and which sections are code."""
    objcopy = re.sub(r"objdump$", "objcopy", objdump)
    nm = re.sub(r"objdump$", "nm", objdump)
    tmp.mkdir(parents=True, exist_ok=True)
    lines = run([objdump, "-h", str(elf)]).splitlines()
    sections, code, data = [], [], []
    for i, line in enumerate(lines):
        parts = line.split()
        if len(parts) < 7 or not parts[0].isdigit():
            continue
        name, vma = parts[1], int(parts[3], 16)
        flags = lines[i + 1] if i + 1 < len(lines) else ""
        if (
            not vma
            or "LOAD" not in flags
            or "CONTENTS" not in flags
            or name.startswith((".xt", ".debug", ".comment"))
        ):
            continue
        target = tmp / f"{name.strip('.').replace('/', '_')}.bin"
        try:
            result = subprocess.run(
                [objcopy, "-O", "binary", "-j", name, str(elf), str(target)],
                capture_output=True,
                check=False,
            )
        except OSError as err:
            fail(f"{objcopy} could not run: {err}")
        if result.returncode != 0:
            fail(f"objcopy {name} failed: {result.stderr.decode()[:300]}")
        size = int(parts[2], 16)
        content = target.read_bytes() if target.exists() else b""
        if size and len(content) != size:
            fail(f"objcopy wrote {len(content)} bytes for {name}, objdump says {size}")
        sections.append(Section(name, vma, content))
        (code if re.search(r"text\d*$", name) else data).append(name)
    if not code:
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
    return Image(sections, number_duplicates(symbols), blank), code, data


def number_duplicates(
    symbols: list[tuple[int, int, str]],
) -> list[tuple[int, int, str]]:
    """Sorted symbols; a name used more than once (static TAG, local lambdas) gets #1, #2... by address.

    Without this, a pointer to one file's static and a pointer to another file's static of the same
    name would read the same.
    """
    symbols = sorted(symbols)
    counts: dict[str, int] = {}
    for _, _, name in symbols:
        counts[name] = counts.get(name, 0) + 1
    seen: dict[str, int] = {}
    out = []
    for addr, size, name in symbols:
        if counts[name] > 1:
            seen[name] = seen.get(name, 0) + 1
            name = f"{name}#{seen[name]}"
        out.append((addr, size, name))
    return out


def code_lines(objdump: str, elf: Path, names: list[str], *, image: Image) -> list[str]:
    # -z: objdump otherwise folds runs of zero bytes into "...", hiding a zero tail of another length
    cmd = [objdump, "-d", "-z", "--no-show-raw-insn"]
    for name in names:
        cmd += ["-j", name]

    def name_it(m: re.Match) -> str:
        return image.name(int(m.group(1), 16)) or m.group(0)

    out = []
    for line in run([*cmd, str(elf)]).splitlines():
        if "file format" in line or not line.strip():
            continue
        if addr := re.match(r"^\s*([0-9a-f]+):", line):
            value = int(addr.group(1), 16)
            if any(lo <= value < hi for lo, hi in image.blank):
                continue
        line = re.sub(r"^\s*[0-9a-f]+:", "", line)  # instruction address
        out.append(HEX.sub(name_it, line))
    return out


def data_words(section: Section, *, image: Image) -> list[str]:
    """The section as 32-bit words; a word that points into the firmware is replaced by what it points at."""
    raw = bytearray(section.data)
    for lo, hi in image.blank:
        lo, hi = max(lo - section.address, 0), min(hi - section.address, len(raw))
        if lo < hi:
            raw[lo:hi] = b"\0" * (hi - lo)
    words = [
        f"size {len(raw)}"
    ]  # a section that gains or loses trailing zero bytes differs
    for i in range(0, len(raw), 4):
        chunk = raw[i : i + 4]
        value = int.from_bytes(chunk, "little")
        if len(chunk) < 4:
            words.append(f"{chunk.hex()}/{len(chunk)}")
        else:
            words.append(image.name(value) or f"{value:x}")
    return words


def compare(objdump: str, elf_a: Path, elf_b: Path) -> list[str]:
    with tempfile.TemporaryDirectory() as tmp:
        image_a, code_a, data_a = load_image(objdump, elf_a, Path(tmp) / "a")
        image_b, code_b, data_b = load_image(objdump, elf_b, Path(tmp) / "b")
    differences = []
    if code_a != code_b or data_a != data_b:
        differences.append(
            f"section lists differ: {code_a + data_a} vs {code_b + data_b}"
        )
    lines_a = code_lines(objdump, elf_a, code_a, image=image_a)
    lines_b = code_lines(objdump, elf_b, code_b, image=image_b)
    if lines_a != lines_b:
        diff = list(difflib.unified_diff(lines_a, lines_b, lineterm="", n=1))
        changed = sum(
            1 for line in diff if line[:1] in "+-" and line[:3] not in ("+++", "---")
        )
        note = ""
        pairs = [(a, b) for a, b in zip(lines_a, lines_b, strict=False) if a != b]
        if len(lines_a) == len(lines_b) and all(
            MOVI.match(a) and MOVI.match(b) for a, b in pairs
        ):
            note = (
                " (only movi immediates differ: log line numbers moving after an edit look like this,"
                " but so does a changed constant; check each value against the source)"
            )
        differences.append(
            f"code: {changed} changed lines{note}\n" + "\n".join(diff[:40])
        )
    by_name_b = {s.name: s for s in image_b.sections}
    for section in image_a.sections:
        other = by_name_b.get(section.name)
        if other is not None and len(section.data) != len(other.data):
            differences.append(
                f"size {section.name}: {len(section.data)} vs {len(other.data)} bytes"
            )
    for section in image_a.sections:
        if section.name in code_a or section.name not in by_name_b:
            continue
        a = data_words(section, image=image_a)
        b = data_words(by_name_b[section.name], image=image_b)
        if a != b:
            changed = [
                (i, x, y) for i, (x, y) in enumerate(zip(a, b, strict=False)) if x != y
            ]
            detail = "; ".join(f"word {i}: {x} -> {y}" for i, x, y in changed[:5])
            differences.append(
                f"data {section.name}: {len(a)} vs {len(b)} words, {len(changed)} differ ({detail})"
            )
    for side, image in (("A", image_a), ("B", image_b)):
        c = image.counts
        print(
            f"{side}: pointers named by symbol {c['symbol']}, by string {c['string']},"
            f" by section and offset only {c['section']}"
        )
    print(f"compared: code {', '.join(code_a)}; data {', '.join(data_a)}")
    return differences


def self_test() -> None:
    """Two images that differ only in which unnamed literal a pointer targets must not compare equal."""
    rodata = Section(".rodata.str1.1", 0x3FFE0000, b"open\0close\0\xff\xfe\xfd\xfc")
    image = Image([rodata], [], [])
    open_ptr, close_ptr, raw_a, raw_b = 0x3FFE0000, 0x3FFE0005, 0x3FFE000B, 0x3FFE000C
    checks = [
        (
            image.name(open_ptr) != image.name(close_ptr),
            "two string literals compare different",
        ),
        (image.name(open_ptr) == "&'open'", "a string literal is named by its text"),
        (
            image.name(raw_a) != image.name(raw_b),
            "two unnamed non-string targets compare different",
        ),
        (
            image.name(0x3F800000) is None,
            "a float outside the image (1.0f) is compared as a value",
        ),
    ]
    meta = Section(".rodata", 0x3FFF0000, b"2026-01-01 00:00:00\0")
    meta2 = Section(".rodata", 0x3FFF0000, b"2026-12-17 22:14:36\0")
    checks.append(
        (
            data_words(meta, image=Image([meta], [], []))
            != data_words(meta2, image=Image([meta2], [], [])),
            "a timestamp outside the build-info symbols compares different",
        )
    )
    blanked = Image([meta], [], [(0x3FFF0000, 0x3FFF0014)])
    blanked2 = Image([meta2], [], [(0x3FFF0000, 0x3FFF0014)])
    checks.append(
        (
            data_words(meta, image=blanked) == data_words(meta2, image=blanked2),
            "a timestamp inside a build-info symbol is ignored",
        )
    )
    short, longer = (
        Section(".data", 0x3FFE8000, b"ABC"),
        Section(".data", 0x3FFE8000, b"ABC\0"),
    )
    checks.append(
        (
            data_words(short, image=Image([short], [], []))
            != data_words(longer, image=Image([longer], [], [])),
            "a section that gained a trailing zero byte compares different",
        )
    )
    dup = number_duplicates([(0x3FFE0000, 5, "TAG"), (0x3FFE0005, 6, "TAG")])
    dup_image = Image([rodata], dup, [])
    checks.append(
        (
            dup_image.name(0x3FFE0000) != dup_image.name(0x3FFE0005),
            "two statics with the same name compare as different targets",
        )
    )
    try:
        run(["/nonexistent/objdump", "-h"])
        launched = True
    except SystemExit as exit_:
        launched = exit_.code != 2
    checks.append((not launched, "a tool that cannot run exits 2"))
    sym_image = Image([rodata], [(0x3FFE0000, 5, "kOpen")], [])
    checks.append(
        (
            sym_image.name(open_ptr + 1) == "&kOpen+1",
            "a symbol target is named symbol+offset",
        )
    )
    for ok, msg in checks:
        print(("ok   " if ok else "FAIL ") + msg)
    sys.exit(0 if all(ok for ok, _ in checks) else 1)


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("build_a", type=Path, nargs="?")
    parser.add_argument("build_b", type=Path, nargs="?")
    parser.add_argument("--objdump")
    parser.add_argument(
        "--self-test",
        action="store_true",
        help="check the pointer naming rules and exit",
    )
    args = parser.parse_args()
    if args.self_test:
        self_test()
    if not (args.build_a and args.build_b):
        parser.error("two build directories are required")
    elf_a, elf_b = find_elf(args.build_a), find_elf(args.build_b)
    print(f"A: {elf_a}\nB: {elf_b}")
    objdump = find_objdump(args.build_a, args.objdump)
    if not shutil.which(objdump) and not Path(objdump).exists():
        fail(f"{objdump} not found")
    differences = compare(objdump, elf_a, elf_b)
    if differences:
        print("different")
        print("\n".join(differences))
        sys.exit(1)
    print("identical")


if __name__ == "__main__":
    main()
