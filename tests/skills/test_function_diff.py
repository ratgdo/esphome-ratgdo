"""Tests for the hardware-test skill's function_diff.py, on made-up objdump output."""

import function_diff as fd  # the path comes from conftest.py
import pytest

DUMP = """
ratgdo.cpp.o:     file format elf32-xtensa-le

Disassembly of section .text._ZN5Store4openEv:

00000000 <_ZN5Store4openEv-0x4>:
\t...
\t\t\t0: R_XTENSA_32\t.irom0.pstr.ratgdo.cpp.152.7

00000004 <_ZN5Store4openEv>:
   4:\tmovi\ta4, 0x167
   7:\tret.n

Disassembly of section .text._ZN5Store5closeEv:

00000000 <_ZN5Store5closeEv>:
   0:\tmovi.n\ta2, 0
   2:\tret.n
"""


def test_parse_joins_the_literal_pool_and_drops_addresses():
    functions = fd.parse(DUMP)
    assert list(functions) == ["_ZN5Store4openEv", "_ZN5Store5closeEv"]
    assert "movi\ta4, 0x167" in functions["_ZN5Store4openEv"]
    assert any("R_XTENSA_32" in line for line in functions["_ZN5Store4openEv"])


def test_parse_joins_an_esp32_literal_section():
    text = DUMP.replace("<_ZN5Store4openEv-0x4>", "<.literal._ZN5Store4openEv>")
    assert fd.parse(text) == fd.parse(DUMP)


def test_flash_string_line_numbers_are_ignored():
    moved_down = DUMP.replace(".cpp.152.7", ".cpp.160.9")
    assert fd.parse(moved_down) == fd.parse(DUMP)


def test_moved_function_is_paired():
    b = DUMP.replace("5Store4openEv", "4Door4openEv")
    assert fd.parse(DUMP) != fd.parse(b)
    assert fd.parse(DUMP, [("5Store4open", "4Door4open")]) == fd.parse(b)


@pytest.mark.parametrize(
    ("b", "expected"),
    [
        (["movi\ta4, 0x168", "ret.n"], "constants"),
        (["movi\ta5, 0x167", "ret.n"], "code (2 lines)"),
        (["movi\ta5, 0x167", "beqz\ta4, 8", "ret.n"], "code (3 lines)"),
    ],
)
def test_kind(b, expected):
    diff = fd.changes(["movi\ta4, 0x167", "ret.n"], b)
    assert fd.kind(diff) == expected


def test_component_objects(tmp_path):
    for layout in ("a/src/esphome/components/ratgdo", "a/src/esphome/components/api"):
        (tmp_path / layout).mkdir(parents=True)
    ratgdo = tmp_path / "a/src/esphome/components/ratgdo"
    (ratgdo / "ratgdo.cpp.o").touch()
    (ratgdo / "ratgdo.cpp.o.d").touch()
    (tmp_path / "a/src/esphome/components/api/api.cpp.o").touch()
    assert list(fd.component_objects(tmp_path)) == ["ratgdo.cpp"]
    second = tmp_path / "b/src/esphome/components/ratgdo"
    second.mkdir(parents=True)
    (second / "ratgdo.cpp.obj").touch()
    with pytest.raises(SystemExit):
        fd.component_objects(tmp_path)


def test_no_objects_is_an_error(tmp_path):
    with pytest.raises(SystemExit):
        fd.component_objects(tmp_path)
