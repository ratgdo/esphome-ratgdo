"""Tests for the hardware-test skill's compare_code.py, with mocked toolchain output."""

from pathlib import Path

import compare_code as cc  # the path comes from conftest.py
import pytest

TEXT = 0x40200000
RODATA = 0x3FFE0000


def image(
    code_target: str = "door_open", rodata: bytes = b"open\0close\0\x01\x02\x03\x04"
) -> cc.Image:
    """A small firmware image: two functions in .text, strings and a pointer table in .rodata."""
    text = cc.Section(".text", TEXT, b"\0" * 64)
    ro = cc.Section(".rodata", RODATA, rodata)
    symbols = cc.number_duplicates(
        [
            (TEXT, 16, "door_open"),
            (TEXT + 16, 16, "door_close"),
            (RODATA + 11, 4, "kTable"),
        ]
    )
    return cc.Image([text, ro], symbols, [])


def fake_compare(monkeypatch, image_a, image_b, lines_a, lines_b):
    """Run compare() with load_image and code_lines replaced by fixed results."""
    images = {"a": image_a, "b": image_b}
    lines = {"a": lines_a, "b": lines_b}
    monkeypatch.setattr(
        cc, "load_image", lambda objdump, elf, nm=None: images[str(elf)]
    )
    monkeypatch.setattr(
        cc, "code_lines", lambda objdump, elf, *, image: lines[str(elf)]
    )
    return cc.compare("objdump", Path("a"), Path("b"))


def test_identical_builds(monkeypatch):
    lines = ["call0\t&door_open+0", "movi\ta2, 0x3e8"]
    assert fake_compare(monkeypatch, image(), image(), lines, list(lines)) == []


def test_changed_instruction(monkeypatch):
    diff = fake_compare(
        monkeypatch, image(), image(), ["movi\ta2, 0x3e8"], ["movi\ta2, 0x7d0"]
    )
    assert diff and diff[0].startswith("code:")


def test_code_section_size_differs(monkeypatch):
    """A .text tail of zeros of another length disassembles the same; the section size must catch it."""
    a = cc.Image([cc.Section(".text", TEXT, b"\x01" * 16 + b"\0" * 16)], [], [])
    b = cc.Image([cc.Section(".text", TEXT, b"\x01" * 16 + b"\0" * 32)], [], [])
    lines = ["movi\ta2, 1", "..."]
    diff = fake_compare(monkeypatch, a, b, lines, list(lines))
    assert any(d.startswith("size .text") for d in diff)


def test_retargeted_call_differs():
    a = image()
    assert a.name(TEXT) != a.name(TEXT + 16)
    assert a.name(TEXT) == "&door_open+0"


def test_changed_data_differs(monkeypatch):
    a = image(rodata=b"open\0close\0\x01\x02\x03\x04")
    b = image(rodata=b"open\0close\0\x01\x02\x03\x05")
    diff = fake_compare(monkeypatch, a, b, [], [])
    assert any(d.startswith("data .rodata") for d in diff)


def test_trailing_zero_byte_differs():
    a = cc.Section(".data", RODATA, b"ABC")
    b = cc.Section(".data", RODATA, b"ABC\0")
    assert cc.data_words(a, image=cc.Image([a], [], [])) != cc.data_words(
        b, image=cc.Image([b], [], [])
    )


def test_unnamed_targets_stay_distinct():
    a = image()
    assert a.name(RODATA) == "&'open'"
    assert a.name(RODATA) != a.name(RODATA + 5)


def test_same_named_statics_are_numbered():
    syms = cc.number_duplicates([(TEXT, 4, "TAG"), (TEXT + 4, 4, "TAG")])
    assert [s[2] for s in syms] == ["TAG#1", "TAG#2"]


def test_value_outside_image_is_kept():
    assert image().name(0x3F800000) is None  # 1.0f


def test_build_info_blanked_only_inside_symbols():
    stamp_a = cc.Section(".rodata", RODATA, b"2026-01-01 00:00:00\0")
    stamp_b = cc.Section(".rodata", RODATA, b"2026-12-17 22:14:36\0")
    plain = (cc.Image([stamp_a], [], []), cc.Image([stamp_b], [], []))
    assert cc.data_words(stamp_a, image=plain[0]) != cc.data_words(
        stamp_b, image=plain[1]
    )
    blank = [(RODATA, RODATA + 20)]
    meta = (cc.Image([stamp_a], [], blank), cc.Image([stamp_b], [], blank))
    assert cc.data_words(stamp_a, image=meta[0]) == cc.data_words(
        stamp_b, image=meta[1]
    )


def test_tool_that_cannot_run_exits_2():
    with pytest.raises(SystemExit) as exit_:
        cc.run(["/nonexistent/objdump", "-h"])
    assert exit_.value.code == 2


def test_tool_with_no_output_exits_2(monkeypatch):
    class Result:
        returncode = 0
        stdout = ""
        stderr = ""

    monkeypatch.setattr(cc.subprocess, "run", lambda *a, **k: Result())
    with pytest.raises(SystemExit) as exit_:
        cc.run(["objdump", "-h"])
    assert exit_.value.code == 2


def test_find_elf(tmp_path):
    (tmp_path / "one" / ".pioenvs" / "x").mkdir(parents=True)
    elf = tmp_path / "one" / ".pioenvs" / "x" / "firmware.elf"
    elf.write_bytes(b"")
    assert cc.find_elf(tmp_path / "one") == elf
    (tmp_path / "idf" / "build").mkdir(parents=True)
    (tmp_path / "idf" / "build" / "bootloader.elf").write_bytes(b"")
    app = tmp_path / "idf" / "build" / "device.elf"
    app.write_bytes(b"")
    assert cc.find_elf(tmp_path / "idf") == app
    (tmp_path / "two" / "a").mkdir(parents=True)
    (tmp_path / "two" / "b").mkdir(parents=True)
    (tmp_path / "two" / "a" / "firmware.elf").write_bytes(b"")
    (tmp_path / "two" / "b" / "firmware.elf").write_bytes(b"")
    with pytest.raises(SystemExit) as exit_:
        cc.find_elf(tmp_path / "two")
    assert exit_.value.code == 2
    with pytest.raises(SystemExit):
        cc.find_elf(tmp_path / "missing")


def test_unnamed_non_string_targets_stay_distinct():
    ro = cc.Section(".rodata", RODATA, b"\xff\xfe\xfd\xfc\xfb\xfa")
    a = cc.Image([ro], [], [])
    assert a.name(RODATA) != a.name(RODATA + 1)
    assert a.name(RODATA).startswith(cc.SECTION)


def test_name_counts_every_use_even_when_cached():
    a = image()
    for _ in range(3):
        a.name(TEXT)
    a.name(RODATA)
    assert a.counts["symbol"] == 3
    assert a.counts["string"] == 1


def test_short_elf_exits_2(monkeypatch, tmp_path):
    """A section that runs past the end of the file is an unreadable build, not an empty section."""
    elf = tmp_path / "firmware.elf"
    elf.write_bytes(b"\0" * 16)
    header = (
        "Idx Name Size VMA LMA File off Algn\n"
        "  0 .text 00000040 40200000 40200000 00000000 2**2\n"
        "                  CONTENTS, ALLOC, LOAD, CODE\n"
    )
    monkeypatch.setattr(cc, "run", lambda cmd: header)
    with pytest.raises(SystemExit) as exit_:
        cc.load_image("objdump", elf)
    assert exit_.value.code == 2


def test_grown_bss_buffer_differs():
    """A resized static buffer only changes .bss, which has no file contents."""
    bss = 0x3FFE8000
    a = cc.Image([], [(bss, 64, "buf")], [], {".bss": (bss, 64)})
    b = cc.Image([], [(bss, 128, "buf")], [], {".bss": (bss, 128)})
    found = cc.zeroed_differences(a, b)
    assert "size .bss: 64 vs 128 bytes" in found
    assert any("buf: 64 -> 128" in line for line in found)
    assert cc.zeroed_differences(a, a) == []


@pytest.mark.parametrize(
    ("objdump", "override", "expected"),
    [
        ("/tc/bin/xtensa-lx106-elf-objdump", None, "/tc/bin/xtensa-lx106-elf-nm"),
        (
            "C:/tc/bin/xtensa-esp32-elf-objdump.exe",
            None,
            "C:/tc/bin/xtensa-esp32-elf-nm.exe",
        ),
        ("/tc/bin/objdump-12", "/tc/bin/nm-12", "/tc/bin/nm-12"),
    ],
)
def test_nm_path(objdump, override, expected):
    assert cc.nm_path(objdump, override) == expected


def test_nm_path_that_cannot_be_derived_exits_2():
    with pytest.raises(SystemExit) as exit_:
        cc.nm_path("/tc/bin/objdump-12")
    assert exit_.value.code == 2


def test_no_sized_symbols_exits_2(monkeypatch, tmp_path):
    """An nm that lists nothing would name every pointer by section offset, silently."""
    elf = tmp_path / "firmware.elf"
    elf.write_bytes(b"\0" * 0x40)
    header = (
        "Idx Name Size VMA LMA File off Algn\n"
        "  0 .text 00000040 40200000 40200000 00000000 2**2\n"
        "                  CONTENTS, ALLOC, LOAD, CODE\n"
    )
    monkeypatch.setattr(cc, "run", lambda cmd: header if "-h" in cmd else "")
    with pytest.raises(SystemExit) as exit_:
        cc.load_image("objdump", elf)
    assert exit_.value.code == 2


def test_a_pointer_into_bss_is_named_by_its_symbol():
    """Code that reads another .bss variable at the same address must not compare equal."""
    bss = 0x3FFE8000
    a = cc.Image([], [(bss, 4, "old_counter")], [], {".bss": (bss, 64)})
    b = cc.Image([], [(bss, 4, "new_counter")], [], {".bss": (bss, 64)})
    assert a.name(bss) == "&old_counter+0"
    assert a.name(bss) != b.name(bss)
    # Past every symbol it is still named by section and offset, not left as a raw address
    assert a.name(bss + 8) == f"{cc.SECTION}.bss+0x8"
