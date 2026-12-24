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


def contents(section, data):
    return f"Contents of section {section}:\n 0000 {data}  ....\n"


def test_flash_strings_compare_by_content():
    old = contents(".irom0.pstr.ratgdo.cpp.152.7", "48690000")
    same = contents(".irom0.pstr.ratgdo.cpp.160.9", "48690000")
    other = contents(".irom0.pstr.ratgdo.cpp.160.9", "486f0000")
    moved_down = DUMP.replace(".cpp.152.7", ".cpp.160.9")
    a = fd.parse(DUMP, strings=fd.flash_strings(old))
    assert any("b'Hi'" in line for line in a["_ZN5Store4openEv"])
    assert fd.parse(moved_down, strings=fd.flash_strings(same)) == a
    assert fd.parse(moved_down, strings=fd.flash_strings(other)) != a


def test_flash_strings_reads_every_row_and_only_flash_strings():
    text = (
        contents(".text.f", "0c020df0")
        + "Contents of section .irom0.pstr.a.cpp.1.2:\n"
        + " 0000 41414141 41414141 41414141 41414141  AAAAAAAAAAAAAAAA\n"
        + " 0010 424200                               BB.\n"
    )
    assert fd.flash_strings(text) == {".irom0.pstr.a.cpp.1.2": f"b'{'A' * 16}BB'"}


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
    assert fd.kind(["movi\ta4, 0x167", "ret.n"], b) == expected


@pytest.mark.parametrize(
    ("b", "expected"),
    [
        (["l32i\ta3, a2, 64", "s8i\ta4, a2, 8"], "offsets (+4)"),
        (["l32i\ta3, a2, 64", "s8i\ta4, a2, 9"], "offsets (+1, +4)"),
        (["l32i\ta3, a5, 64", "s8i\ta4, a2, 8"], "code (2 lines)"),  # another object
        (["l16ui\ta3, a2, 64", "s8i\ta4, a2, 8"], "code (2 lines)"),  # another size
    ],
)
def test_a_moved_member_shows_as_an_offset_shift(b, expected):
    assert fd.kind(["l32i.n\ta3, a2, 60", "s8i\ta4, a2, 8"], b) == expected


def test_a_load_moved_across_a_call_is_code():
    a = ["movi\ta2, 1", "call0\t0 <emit>", "nop.n"]
    b = ["call0\t0 <emit>", "movi\ta2, 1", "nop.n"]
    assert fd.kind(a, b) == "code (2 lines)"


@pytest.fixture
def compare(monkeypatch, tmp_path, capsys):
    """Runs main() on two dumps in place of two builds: its exit code and output."""

    def _compare(a, b, *options):
        dumps = {}
        for name, dump in (("a", a), ("b", b)):
            ratgdo = tmp_path / name / "components/ratgdo"
            ratgdo.mkdir(parents=True, exist_ok=True)
            (ratgdo / "ratgdo.cpp.o").touch()
            dumps[str(ratgdo / "ratgdo.cpp.o")] = dump
        monkeypatch.setattr(
            fd, "run", lambda cmd: "" if "-s" in cmd else dumps[cmd[-1]]
        )
        monkeypatch.setattr(fd, "find_objdump", lambda build, path: "objdump")
        argv = ["function_diff.py", str(tmp_path / "a"), str(tmp_path / "b"), *options]
        monkeypatch.setattr("sys.argv", argv)
        with pytest.raises(SystemExit) as stop:
            fd.main()
        return stop.value.code, capsys.readouterr().out

    return _compare


def test_main_same_build(compare):
    code, out = compare(DUMP, DUMP)
    assert code == 0
    assert out == "2 functions, 0 differ\n"


def test_main_labels_and_shows_each_side(compare):
    b = DUMP.replace("5Store4openEv", "4Door4openEv")
    code, out = compare(DUMP, b, "--show", "open")
    assert code == 1
    assert "only A           ratgdo.cpp: _ZN5Store4openEv\n" in out
    assert "only B           ratgdo.cpp: _ZN4Door4openEv\n" in out
    assert "    -movi\ta4, 0x167" in out
    assert "    +movi\ta4, 0x167" in out


def test_main_moved_renames_build_a_only(compare):
    b = DUMP.replace("5Store4openEv", "4Door4openEv")
    assert compare(DUMP, b, "--moved", "5Store4open=4Door4open")[0] == 0
    code, out = compare(b, DUMP, "--moved", "5Store4open=4Door4open")
    assert code == 1
    assert "only B           ratgdo.cpp: _ZN5Store4openEv\n" in out


def test_main_rejects_moved_without_a_new_name(compare):
    assert compare(DUMP, DUMP, "--moved", "5Store4open")[0] == 2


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


def test_a_function_moved_to_another_file_is_compared_with_its_old_copy():
    a = {("ratgdo.cpp", "f"): ["ret.n"], ("ratgdo.cpp", "g"): ["ret.n"]}
    b = {("dry_contact.cpp", "f"): ["nop.n"], ("ratgdo.cpp", "g"): ["ret.n"]}
    assert fd.pair_moved_files(a, b) == {("ratgdo.cpp", "f"): ("dry_contact.cpp", "f")}
    # in two files of B: no way to say which one is its copy
    b["secplus1.cpp", "f"] = ["ret.n"]
    assert fd.pair_moved_files(a, b) == {}
