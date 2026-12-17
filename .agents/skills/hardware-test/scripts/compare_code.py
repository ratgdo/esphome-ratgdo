"""Compare two ratgdo builds: same machine code and same constant data, apart from addresses.

  compare_code.py BUILD_DIR_A BUILD_DIR_B [--objdump PATH]

Code sections are disassembled; a value that points into the firmware's own loaded sections is
replaced by the symbol and offset it lands in (from nm), so a call or load of a different target
differs, and every other constant (0x3e8, a float's bit pattern) is compared as it is. A float whose
bit pattern happens to fall inside a loaded section is compared by that symbol name too, so the two
builds still differ if it changes. Data sections
(.rodata, .data, ...) are compared word by word; a 32-bit word that points into a loaded section is
compared by the symbol it lands in (`&name+offset`), so a function pointer or vtable entry that now
points elsewhere differs. The build information ESPHome embeds (build time string, build time,
config hash) is blanked. Log calls carry their source line numbers, so an edit that adds or removes
lines (even comments) changes some immediates; the report says when that is all that changed.

Exit 0 and "identical" when both match, 1 with a summary when they differ, 2 when a build or the
toolchain cannot be read. Run it per build variant (Sec+2, Sec+1, dry contact, encoder). Identical code
narrows what a refactor needs on a board; it does not replace the board test.
"""

import argparse
import bisect
import difflib
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

HEX = re.compile(r"(?<![0-9A-Za-z_])(?:0x)?([0-9a-fA-F]{4,})(?![0-9A-Za-z_])")
BUILD_INFO = re.compile(
    r"ESPHOME_(CONFIG_HASH|CONFIG_VERSION_HASH|BUILD_TIME|BUILD_TIME_STR|COMMENT_STR|COMMENT_SIZE)E?$"
)
MOVI = re.compile(r"^\s*movi(?:\.n)?\s+a\d+, (?:0x)?[0-9a-f]+\s*$")
BUILD_TIME = re.compile(rb"\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}(?: [-+]\d{4})?")


def fail(msg: str) -> None:
    print(msg, file=sys.stderr)
    sys.exit(2)


Ranges = list[tuple[int, int]]


def is_address(value: int, ranges: Ranges) -> bool:
    """A value that points into one of the ELF's loaded sections; other words (floats, counts) are kept."""
    return any(lo <= value < hi for lo, hi in ranges)


def loaded_ranges(objdump: str, elf: Path) -> Ranges:
    ranges = []
    for line in run([objdump, "-h", str(elf)]).splitlines():
        parts = line.split()
        if (
            len(parts) >= 7
            and parts[0].isdigit()
            and not parts[1].startswith((".xt", ".debug", ".comment"))
        ):
            vma, size = int(parts[3], 16), int(parts[2], 16)
            if vma and size:
                ranges.append((vma, vma + size))
    return ranges


def find_elf(build: Path) -> Path:
    elfs = sorted(build.rglob("firmware.elf"))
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


def run(cmd: list[str]) -> str:
    result = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if result.returncode != 0 or not result.stdout.strip():
        fail(f"{' '.join(cmd)} failed: {result.stderr.strip()[:300]}")
    return result.stdout


def sections(objdump: str, elf: Path) -> tuple[list[str], list[str], list[str]]:
    """Code sections, data sections, and loaded sections with contents that fit neither (not compared)."""
    code, data, other = [], [], []
    lines = run([objdump, "-h", str(elf)]).splitlines()
    for i, line in enumerate(lines):
        parts = line.split()
        if len(parts) < 7 or not parts[0].isdigit():
            continue
        name, flags = parts[1], lines[i + 1] if i + 1 < len(lines) else ""
        if re.search(r"text\d*$", name):
            code.append(name)
        elif not name.startswith(".xt") and re.search(r"(^|\.)(ro)?data($|\.)", name):
            data.append(name)
        elif "CONTENTS" in flags and "LOAD" in flags:
            other.append(name)
    if not code:
        fail(f"no code sections in {elf}")
    return code, data, other


def code_lines(
    objdump: str,
    elf: Path,
    names: list[str],
    *,
    skip: Ranges,
    loaded: Ranges,
    syms,
    counter: list[int],
) -> list[str]:
    cmd = [objdump, "-d", "--no-show-raw-insn"]
    for name in names:
        cmd += ["-j", name]
    out = []
    for line in run([*cmd, str(elf)]).splitlines():
        if "file format" in line or not line.strip():
            continue
        if addr := re.match(r"^\s*([0-9a-f]+):", line):
            value = int(addr.group(1), 16)
            if any(lo <= value < hi for lo, hi in skip):
                continue
        line = re.sub(r"^\s*[0-9a-f]+:", "", line)  # instruction address

        # A value that points into the firmware is compared by the symbol it lands in, not its address
        def name_it(m: re.Match) -> str:
            value = int(m.group(1), 16)
            if not is_address(value, loaded):
                return m.group(0)
            counter[0] += 1
            return pointer_name(value, syms)

        out.append(
            HEX.sub(
                name_it,
                line,
            )
        )
    return out


def build_info_ranges(objdump: str, elf: Path) -> list[tuple[int, int]]:
    """Address ranges of the per-build values ESPHome embeds (ESPHOME_CONFIG_HASH, ESPHOME_BUILD_TIME, ...)."""
    nm = re.sub(r"objdump$", "nm", objdump)
    ranges = []
    for line in run([nm, "-S", str(elf)]).splitlines():
        parts = line.split()
        if len(parts) == 4 and BUILD_INFO.search(parts[3]):
            start = int(parts[0], 16)
            ranges.append((start, start + int(parts[1], 16)))
    return ranges


def section_addresses(objdump: str, elf: Path) -> dict[str, int]:
    out = {}
    for line in run([objdump, "-h", str(elf)]).splitlines():
        parts = line.split()
        if len(parts) >= 7 and parts[0].isdigit():
            out[parts[1]] = int(parts[3], 16)
    return out


def symbols(objdump: str, elf: Path) -> list[tuple[int, int, str]]:
    """(address, size, name) of every sized symbol, sorted, to name what a pointer points at."""
    nm = re.sub(r"objdump$", "nm", objdump)
    out = []
    for line in run([nm, "-S", "-C", str(elf)]).splitlines():
        parts = line.split(maxsplit=3)
        if (
            len(parts) == 4
            and re.fullmatch(r"[0-9a-f]+", parts[0])
            and re.fullmatch(r"[0-9a-f]+", parts[1])
        ):
            out.append((int(parts[0], 16), int(parts[1], 16), parts[3]))
    return sorted(out)


def pointer_name(value: int, syms: list[tuple[int, int, str]]) -> str:
    """The symbol (plus offset) a pointer lands in, or a plain marker when no sized symbol holds it."""
    i = bisect.bisect_right(syms, (value, float("inf"), "")) - 1
    if i >= 0:
        addr, size, name = syms[i]
        if addr <= value < addr + max(size, 1):
            return f"&{name}+{value - addr}"
    return "&?"


def data_words(
    objdump: str,
    elf: Path,
    name: str,
    tmp: Path,
    *,
    blank: Ranges,
    loaded: Ranges,
    syms,
) -> list[str]:
    """The section as 32-bit words; a word that points into the firmware is replaced by what it points at."""
    objcopy = re.sub(r"objdump$", "objcopy", objdump)
    tmp.mkdir(parents=True, exist_ok=True)
    target = tmp / f"{name.strip('.')}.bin"
    result = subprocess.run(
        [objcopy, "-O", "binary", "-j", name, str(elf), str(target)],
        capture_output=True,
        check=False,
    )
    if result.returncode != 0:
        fail(f"objcopy {name} failed: {result.stderr.decode()[:300]}")
    raw = bytearray(target.read_bytes())
    base = section_addresses(objdump, elf)[name]
    for lo, hi in blank:
        lo, hi = max(lo - base, 0), min(hi - base, len(raw))
        if lo < hi:
            raw[lo:hi] = b"\0" * (hi - lo)
    for match in BUILD_TIME.finditer(raw):
        raw[match.start() : match.end()] = b"\0" * (match.end() - match.start())
    words = []
    for i in range(0, len(raw), 4):
        value = int.from_bytes(raw[i : i + 4], "little")
        words.append(
            pointer_name(value, syms) if is_address(value, loaded) else f"{value:x}"
        )
    return words


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("build_a", type=Path)
    parser.add_argument("build_b", type=Path)
    parser.add_argument("--objdump")
    args = parser.parse_args()
    elf_a, elf_b = find_elf(args.build_a), find_elf(args.build_b)
    objdump = find_objdump(args.build_a, args.objdump)
    if not shutil.which(objdump) and not Path(objdump).exists():
        fail(f"{objdump} not found")
    print(f"A: {elf_a}\nB: {elf_b}")
    code_a, data_a, other_a = sections(objdump, elf_a)
    code_b, data_b, other_b = sections(objdump, elf_b)
    differences = []
    if code_a != code_b or data_a != data_b:
        differences.append(
            f"section lists differ: {code_a + data_a} vs {code_b + data_b}"
        )
    if other_a or other_b:
        print(
            f"not compared (loaded, neither code nor data): {sorted(set(other_a) | set(other_b))}"
        )
    blank_a, blank_b = (
        build_info_ranges(objdump, elf_a),
        build_info_ranges(objdump, elf_b),
    )
    loaded_a, loaded_b = loaded_ranges(objdump, elf_a), loaded_ranges(objdump, elf_b)
    syms_a, syms_b = symbols(objdump, elf_a), symbols(objdump, elf_b)
    named_a, named_b = [0], [0]
    lines_a = code_lines(
        objdump,
        elf_a,
        code_a,
        skip=blank_a,
        loaded=loaded_a,
        syms=syms_a,
        counter=named_a,
    )
    lines_b = code_lines(
        objdump,
        elf_b,
        code_b,
        skip=blank_b,
        loaded=loaded_b,
        syms=syms_b,
        counter=named_b,
    )
    print(
        f"code: {named_a[0]} / {named_b[0]} address values compared by the symbol they point into"
    )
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
    with tempfile.TemporaryDirectory() as tmp:
        for name in sorted(set(data_a) & set(data_b)):
            a = data_words(
                objdump,
                elf_a,
                name,
                Path(tmp) / "a",
                blank=blank_a,
                loaded=loaded_a,
                syms=syms_a,
            )
            b = data_words(
                objdump,
                elf_b,
                name,
                Path(tmp) / "b",
                blank=blank_b,
                loaded=loaded_b,
                syms=syms_b,
            )
            pointers = sum(1 for word in a if word.startswith("&"))
            print(
                f"data {name}: {len(a)} words, {pointers} compared by the symbol they point into"
            )
            if a != b:
                changed = [
                    (i, x, y)
                    for i, (x, y) in enumerate(zip(a, b, strict=False))
                    if x != y
                ]
                detail = "; ".join(f"word {i}: {x} -> {y}" for i, x, y in changed[:5])
                differences.append(
                    f"data {name}: {len(a)} vs {len(b)} words, {len(changed)} differ ({detail})"
                )
    if differences:
        print("different")
        print("\n".join(differences))
        sys.exit(1)
    print(f"identical (code: {', '.join(code_a)}; data: {', '.join(data_a)})")


if __name__ == "__main__":
    main()
