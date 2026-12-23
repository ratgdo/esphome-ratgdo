"""Tests for scripts/clang_tidy.py."""

import json
from pathlib import Path
import sys

import pytest
import yaml

from scripts.clang_tidy import (
    clang_flags,
    compiler_and_flags,
    find_compile_commands,
    findings,
    main,
)

ROOT = Path(__file__).parents[2]
COVER = "src/esphome/components/ratgdo/cover/ratgdo_cover.cpp"


def fake_tool(path: Path, body: str) -> None:
    path.write_text(f"#!{sys.executable}\nimport sys\n{body}\n")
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


def test_ccache_is_dropped() -> None:
    entry = {"directory": "/b", "command": "/bin/ccache /t/xtensa-g++ -Os -c a.cpp"}
    assert compiler_and_flags(entry) == ("/t/xtensa-g++", ["-Os", "-c", "a.cpp"])


def test_argument_files_are_read(tmp_path: Path) -> None:
    (tmp_path / "flags").write_text("-mlongcalls -Wall\n")
    entry = {"directory": str(tmp_path), "command": "/t/xtensa-g++ @flags -Os"}
    assert compiler_and_flags(entry)[1] == ["-mlongcalls", "-Wall", "-Os"]


def test_flags_for_clang(tmp_path: Path) -> None:
    args = [
        *("-DUSE_ESP32", "-mlongcalls", "-std=gnu++2b", "-Werror=all", "-MF", "x.d"),
        *("-include", "cmake_pch.hxx", "-include", "stubs.h"),
        *(f"-I{tmp_path}/src", "-I/idf/include", "-c", "a.cpp", "-o", "a.o"),
    ]
    flags = clang_flags(args, tmp_path / "src", ["/gcc/include"])
    assert "-DUSE_ESP32" in flags
    assert "-std=gnu++20" in flags
    assert flags[-6:] == [
        *("-I", f"{tmp_path}/src"),
        *("-isystem", "/gcc/include", "-isystem", "/idf/include"),
    ]
    assert flags[flags.index("-include") + 1] == "stubs.h"
    dropped = {
        "-mlongcalls",
        "-std=gnu++2b",
        "-Werror=all",
        "x.d",
        "cmake_pch.hxx",
        "a.cpp",
        "a.o",
    }
    assert dropped.isdisjoint(flags)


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


def test_a_missing_clang_tidy_fails_the_run(build: Path) -> None:
    with pytest.raises(FileNotFoundError):
        main()


def test_ci_checks_boards_that_exist() -> None:
    workflow = yaml.safe_load((ROOT / ".github/workflows/build.yml").read_text())
    boards = workflow["jobs"]["clang-tidy"]["strategy"]["matrix"]["board"]
    assert boards
    assert [b for b in boards if not (ROOT / f"{b}.yaml").is_file()] == []
