"""Tests for scripts/clang_tidy.py."""

import json
from pathlib import Path
import re
import sys

import pytest
import yaml

from scripts.clang_tidy import clang_flags, find_compile_commands, findings, main

ROOT = Path(__file__).parents[2]
COVER = "src/esphome/components/ratgdo/cover/ratgdo_cover.cpp"


def fake_tool(path: Path, body: str) -> None:
    path.write_text(f"#!{sys.executable}\nimport sys\n{body}\n", encoding="utf-8")
    path.chmod(0o755)


@pytest.fixture
def build(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Path:
    """A finished build with one ratgdo source, one of ESPHome's, and a stand-in compiler."""
    tools = tmp_path / "tools"
    tools.mkdir()
    fake_tool(
        tools / "xtensa-g++",
        "sys.stderr.write('#include <...> search starts here:\\n /gcc/include\\nEnd of search list.\\n')",
    )
    monkeypatch.setenv("PATH", str(tools))
    build_dir = tmp_path / "ratgdo"
    files = [build_dir / COVER, build_dir / "src/esphome/core/log.cpp"]
    (build_dir / "build").mkdir(parents=True)
    (build_dir / "build/compile_commands.json").write_text(
        json.dumps(
            [
                {
                    "directory": str(build_dir),
                    "file": str(file),
                    "command": f"{tools}/xtensa-g++ -DUSE_ESP32 -c {file} -o x.o",
                }
                for file in files
            ]
        )
    )
    monkeypatch.setattr(sys, "argv", ["clang_tidy.py", str(build_dir), "-j", "1"])
    return build_dir


def test_flags_for_clang(build: Path) -> None:
    compiler = build.parent / "tools/xtensa-g++"
    command = (
        f"{compiler} -DUSE_ESP32 @flags -std=gnu++2b -Werror=all -Wall -fno-exceptions"
        f" -include cmake_pch.hxx -Isrc -I{build}/src/own -I/idf/include -c a.cpp -o a.o"
    )
    (build / "flags").write_text("-mlongcalls -fno-tree-switch-conversion\n")
    entry = {"directory": str(build), "file": "a.cpp", "command": command}
    flags = clang_flags(entry, build / "src")
    assert flags[flags.index("-fno-exceptions") :] == [
        *("-fno-exceptions", "-Wall", "-DUSE_ESP32"),
        *("-I", f"{build}/src", "-I", f"{build}/src/own"),
        *("-isystem", "/gcc/include", "-isystem", "/idf/include"),
    ]
    assert "-std=gnu++20" in flags


def test_findings_name_the_files_of_the_repository() -> None:
    component = Path("/b/src/esphome/components/ratgdo")
    output = f"{component}/cover/../ratgdo.h:1:2: error: one [a]\n  1 | x\n{component}/a.h:3:4: error: two [b]\n"
    assert findings(output, component)[1:] == [
        "components/ratgdo/ratgdo.h:1:2: error: one [a]\n  1 | x\n",
        "components/ratgdo/a.h:3:4: error: two [b]\n",
    ]


def test_a_board_that_is_not_compiled(tmp_path: Path) -> None:
    with pytest.raises(SystemExit, match="compile the board first"):
        find_compile_commands(tmp_path)


def test_a_build_without_the_component(build: Path) -> None:
    (build / "build/compile_commands.json").write_text("[]")
    with pytest.raises(SystemExit, match="has no ratgdo sources"):
        main()


def test_a_clean_build_passes(build: Path, capsys: pytest.CaptureFixture[str]) -> None:
    fake_tool(build.parent / "tools/clang-tidy", "")
    assert main() == 0
    assert "0 of 1 files failed" in capsys.readouterr().out


def test_a_finding_fails_the_run(
    build: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    fake_tool(
        build.parent / "tools/clang-tidy",
        "print(sys.argv[sys.argv.index('--') - 1] + ':1:2: error: bad [check]'); sys.exit(1)",
    )
    assert main() == 1
    out = capsys.readouterr().out
    assert "components/ratgdo/cover/ratgdo_cover.cpp:1:2: error: bad [check]" in out
    assert "1 of 1 files failed" in out


def test_a_finding_in_a_shared_header_is_shown_once(
    build: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    commands = build / "build/compile_commands.json"
    entries = json.loads(commands.read_text())
    light = str(build / "src/esphome/components/ratgdo/light/light.cpp")
    commands.write_text(json.dumps([*entries, {**entries[0], "file": light}]))
    fake_tool(
        build.parent / "tools/clang-tidy",
        "source = sys.argv[sys.argv.index('--') - 1]\n"
        "print(source.rsplit('/', 1)[0] + '/../ratgdo.h:1:2: error: bad [check]')\n"
        "sys.exit(f'{len(source)} warnings')",
    )
    assert main() == 1
    out = capsys.readouterr().out
    assert out.count("components/ratgdo/ratgdo.h:1:2: error: bad [check]") == 1
    assert "2 of 2 files failed" in out


def test_a_missing_clang_tidy_fails_the_run(build: Path) -> None:
    with pytest.raises(FileNotFoundError):
        main()


def test_an_error_of_clang_tidy_itself_is_shown(
    build: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    fake_tool(
        build.parent / "tools/clang-tidy",
        "print('partly done'); sys.exit('bad configuration')",
    )
    assert main() == 1
    assert "bad configuration" in capsys.readouterr().out


def test_ci_checks_each_kind_of_board() -> None:
    def kinds(board: str) -> set[tuple[str, str]]:
        """Its protocol with or without an encoder, and its chip with the protocol."""
        text = (ROOT / f"{board}.yaml").read_text()
        base = re.search(r"files: \[(base\w*)\.yaml\]", text)[1]
        chip = re.search(r"^(esp32|esp8266):", text, re.MULTILINE)[1]
        return {("board", base), (chip, base.removesuffix("_enc"))}

    jobs = yaml.safe_load((ROOT / ".github/workflows/build.yml").read_text())["jobs"]
    built = jobs["build"]["strategy"]["matrix"]["firmware"]
    checked = jobs["clang-tidy"]["strategy"]["matrix"]["board"]
    wanted = set().union(*(kinds(Path(b["file"]).stem) for b in built))
    assert wanted == set().union(*map(kinds, checked))
