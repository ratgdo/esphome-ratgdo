"""Compare two ratgdo builds: same machine code and same constant data, apart from addresses.

  compare_code.py BUILD_DIR_A BUILD_DIR_B [--objdump PATH]

Code sections are disassembled and compared with absolute addresses masked (branch and call targets,
literal and data addresses in the chip's memory map); small constants such as 0x3e8 are kept, so a
changed timeout shows up. Data sections (.rodata, .data, ...) are compared byte for byte, with 32-bit
words that look like addresses masked and the build information ESPHome embeds (build time string, build
time, config hash) blanked. Log calls carry their source line numbers, so an edit that adds or removes
lines (even comments) changes some immediates; the report says when that is all that changed.

Exit 0 and "identical" when both match, 1 with a summary when they differ, 2 when a build or the
toolchain cannot be read. Run it per build variant (Sec+2, Sec+1, dry contact, encoder). Identical code
narrows what a refactor needs on a board; it does not replace the board test.
"""

import argparse
import difflib
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

# Instruction, data and flash mapped addresses on ESP8266 and ESP32 chips
ADDRESS_RANGES = (
    (0x3F000000, 0x3FFFFFFF),
    (0x40000000, 0x4FFFFFFF),
    (0x50000000, 0x60FFFFFF),
)
HEX = re.compile(r"(?<![0-9A-Za-z_])(?:0x)?([0-9a-fA-F]{4,})(?![0-9A-Za-z_])")
BUILD_INFO = re.compile(
    r"ESPHOME_(CONFIG_HASH|CONFIG_VERSION_HASH|BUILD_TIME|BUILD_TIME_STR|COMMENT_STR|COMMENT_SIZE)E?$"
)
MOVI = re.compile(r"^\s*movi(?:\.n)?\s+a\d+, (?:0x)?[0-9a-f]+\s*$")
BUILD_TIME = re.compile(rb"\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}(?: [-+]\d{4})?")


def fail(msg: str) -> None:
    print(msg, file=sys.stderr)
    sys.exit(2)


def is_address(value: int) -> bool:
    return any(lo <= value <= hi for lo, hi in ADDRESS_RANGES)


def find_elf(build: Path) -> Path:
    elfs = sorted(build.rglob("firmware.elf"))
    if not elfs:
        fail(f"no firmware.elf under {build}")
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


def sections(objdump: str, elf: Path) -> tuple[list[str], list[str]]:
    code, data = [], []
    for line in run([objdump, "-h", str(elf)]).splitlines():
        parts = line.split()
        if len(parts) < 7 or not parts[0].isdigit():
            continue
        name = parts[1]
        if name.endswith("text"):
            code.append(name)
        elif not name.startswith(".xt") and re.search(r"(^|\.)(ro)?data($|\.)", name):
            data.append(name)
    if not code:
        fail(f"no code sections in {elf}")
    return code, data


def mask_hex(match: re.Match) -> str:
    return "ADDR" if is_address(int(match.group(1), 16)) else match.group(0)


def code_lines(
    objdump: str, elf: Path, names: list[str], skip: list[tuple[int, int]]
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
        line = re.sub(r"<[^>]*>", "", line)  # symbol+offset annotations
        out.append(HEX.sub(mask_hex, line))
    return out


def build_info_ranges(objdump: str, elf: Path) -> list[tuple[int, int]]:
    """Address ranges of the per-build values ESPHome embeds (ESPHOME_CONFIG_HASH, ESPHOME_BUILD_TIME, ...)."""
    nm = objdump.replace("objdump", "nm")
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


def data_bytes(
    objdump: str, elf: Path, name: str, tmp: Path, blank: list[tuple[int, int]]
) -> bytes:
    objcopy = objdump.replace("objdump", "objcopy")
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
    for i in range(0, len(raw) - 3, 4):
        if is_address(int.from_bytes(raw[i : i + 4], "little")):
            raw[i : i + 4] = b"\0\0\0\0"
    return bytes(raw)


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
    code_a, data_a = sections(objdump, elf_a)
    code_b, data_b = sections(objdump, elf_b)
    differences = []
    if code_a != code_b or data_a != data_b:
        differences.append(
            f"section lists differ: {code_a + data_a} vs {code_b + data_b}"
        )
    blank_a, blank_b = (
        build_info_ranges(objdump, elf_a),
        build_info_ranges(objdump, elf_b),
    )
    lines_a, lines_b = (
        code_lines(objdump, elf_a, code_a, blank_a),
        code_lines(objdump, elf_b, code_b, blank_b),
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
            a = data_bytes(objdump, elf_a, name, Path(tmp) / "a", blank_a)
            b = data_bytes(objdump, elf_b, name, Path(tmp) / "b", blank_b)
            if a != b:
                differences.append(f"data {name}: {len(a)} vs {len(b)} bytes differ")
    if differences:
        print("different")
        print("\n".join(differences))
        sys.exit(1)
    print(f"identical (code: {', '.join(code_a)}; data: {', '.join(data_a)})")


if __name__ == "__main__":
    main()
