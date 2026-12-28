"""Tests for ratgdo_ref: one release or branch for all the YAMLs and the component."""

from pathlib import Path
import re
import shutil
import subprocess

from esphome.core import CORE
import pytest

from .conftest import generate_cpp

ROOT = Path(__file__).parents[2]
BOARDS = sorted((ROOT / "static").rglob("v*.yaml"))
BASES = sorted(ROOT.glob("base*.yaml"))
GITHUB = "https://github.com/ratgdo/esphome-ratgdo"
MAIN_MARK = "Firmware Version of main"


@pytest.mark.parametrize("path", [*BOARDS, *BASES], ids=lambda p: p.stem)
def test_yaml_takes_its_files_from_ratgdo_ref(path: Path) -> None:
    text = path.read_text(encoding="utf-8")
    assert re.findall(r"^  ratgdo_ref: (.*)$", text, re.MULTILINE) == ["main"]
    assert re.findall(r" ref: (.*)", text) == ["${ratgdo_ref}"]


@pytest.mark.parametrize("path", BOARDS, ids=lambda p: p.stem)
def test_board_shares_the_checkout_of_an_adopted_config(path: Path) -> None:
    """ESPHome adds .git to a github:// package, and keeps a checkout for each spelling of the URL."""
    assert f"\n    url: {GITHUB}.git\n" in path.read_text(encoding="utf-8")


@pytest.fixture(scope="module")
def repository(tmp_path_factory: pytest.TempPathFactory) -> Path:
    """A copy of this checkout as a repository: a tag v1, and a main that differs."""
    repo = tmp_path_factory.mktemp("github")

    def git(*args: str) -> None:
        identity = ("-c", "user.name=t", "-c", "user.email=t@example.com")
        unsigned = ("-c", "commit.gpgsign=false", "-c", "tag.gpgsign=false")
        subprocess.run(
            ("git", *identity, *unsigned, *args),
            cwd=repo,
            check=True,
            capture_output=True,
        )

    shutil.copytree(
        ROOT / "components",
        repo / "components",
        ignore=shutil.ignore_patterns("__pycache__"),
    )
    for source in (*BASES, ROOT / "static/v32board.yaml"):
        shutil.copy(source, repo)
    git("init", "-b", "main")
    git("add", ".")
    git("commit", "-m", "Release")
    git("tag", "v1")
    base = repo / "base.yaml"
    text = base.read_text(encoding="utf-8")
    assert "Firmware Version" in text
    base.write_text(text.replace("Firmware Version", MAIN_MARK), encoding="utf-8")
    git("commit", "-a", "-m", "Main")
    return repo


@pytest.fixture(autouse=True)
def _github(repository: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Have git fetch from the copy instead of GitHub."""
    monkeypatch.setenv("GIT_CONFIG_COUNT", "2")
    for i, url in enumerate((GITHUB, f"{GITHUB}.git")):
        monkeypatch.setenv(f"GIT_CONFIG_KEY_{i}", f"url.file://{repository}.insteadOf")
        monkeypatch.setenv(f"GIT_CONFIG_VALUE_{i}", url)


def component_ref() -> str:
    """The release or branch the component of the last config came from."""
    return CORE.config["external_components"][0]["source"]["ref"]


def test_one_setting_builds_a_release(tmp_path: Path) -> None:
    cpp = generate_cpp(
        tmp_path,
        """
substitutions:
  ratgdo_ref: v1
packages:
  ratgdo: github://ratgdo/esphome-ratgdo/v32board.yaml@${ratgdo_ref}
""",
    )
    assert MAIN_MARK not in cpp
    assert component_ref() == "v1"


def test_a_downloaded_board_yaml_builds_a_release(tmp_path: Path) -> None:
    """Its ratgdo_ref wins over that of the base YAML."""
    board = (ROOT / "static/v32board.yaml").read_text(encoding="utf-8")
    cpp = generate_cpp(tmp_path, board.replace("ratgdo_ref: main", "ratgdo_ref: v1"))
    assert MAIN_MARK not in cpp
    assert component_ref() == "v1"


def test_an_adopted_config_still_builds_main(tmp_path: Path) -> None:
    cpp = generate_cpp(
        tmp_path,
        """
packages:
  ratgdo: github://ratgdo/esphome-ratgdo/v32board.yaml@main
""",
    )
    assert MAIN_MARK in cpp
    assert component_ref() == "main"
    assert len(list(tmp_path.glob(".esphome/packages/*/.git"))) == 1


def test_a_board_yaml_saved_before_still_builds_main(tmp_path: Path) -> None:
    """It names main itself and has no ratgdo_ref; the base YAML brings that."""
    board = (ROOT / "static/v32board.yaml").read_text(encoding="utf-8")
    board = board.replace("  ratgdo_ref: main\n", "").replace("${ratgdo_ref}", "main")
    board = board.replace(f"{GITHUB}.git", GITHUB)
    assert "ratgdo_ref" not in board
    cpp = generate_cpp(tmp_path, board)
    assert MAIN_MARK in cpp
    assert component_ref() == "main"
