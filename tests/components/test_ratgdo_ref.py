"""Tests for ratgdo_ref: one branch or release for all the YAMLs and the component."""

import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

ROOT = Path(__file__).parents[2]
BOARDS = sorted((ROOT / "static").rglob("v*.yaml"))
BASES = sorted(ROOT.glob("base*.yaml"))
GITHUB = "https://github.com/ratgdo/esphome-ratgdo"
MAIN_MARK = "Firmware Version of main"


@pytest.mark.parametrize("path", [*BOARDS, *BASES], ids=lambda p: p.stem)
def test_yaml_takes_its_files_from_ratgdo_ref(path: Path) -> None:
    text = path.read_text(encoding="utf-8")
    assert text.count("\n  ratgdo_ref: main\n") == 1
    assert text.count(" ref: ${ratgdo_ref}\n") == 1
    assert text.count(" ref: ") == 1


@pytest.mark.parametrize("path", BOARDS, ids=lambda p: p.stem)
def test_board_shares_the_checkout_of_an_adopted_config(path: Path) -> None:
    """ESPHome adds .git to a github:// package, and keeps a checkout for each spelling of the URL."""
    assert f"\n    url: {GITHUB}.git\n" in path.read_text(encoding="utf-8")


@pytest.fixture(scope="module")
def github(tmp_path_factory: pytest.TempPathFactory) -> dict[str, str]:
    """The environment in which GitHub's repository is a copy of this checkout: a tag v1, and a main that differs."""
    repo = tmp_path_factory.mktemp("github")

    def git(*args: str) -> None:
        identity = ("-c", "user.name=t", "-c", "user.email=t@example.com")
        options = ("-c", "commit.gpgsign=false", "-c", "tag.gpgsign=false")
        subprocess.run(
            ("git", *identity, *options, *args),
            cwd=repo,
            check=True,
            capture_output=True,
        )

    shutil.copytree(
        ROOT / "components",
        repo / "components",
        ignore=shutil.ignore_patterns("__pycache__"),
    )
    for source in BASES:
        shutil.copy(source, repo)
    shutil.copy(ROOT / "static/v32board.yaml", repo)
    git("init", "-b", "main")
    git("add", ".")
    git("commit", "-m", "Release")
    git("tag", "v1")
    base = repo / "base.yaml"
    text = base.read_text(encoding="utf-8")
    assert "Firmware Version" in text
    base.write_text(text.replace("Firmware Version", MAIN_MARK), encoding="utf-8")
    git("commit", "-a", "-m", "Main")
    return {
        **os.environ,
        "GIT_CONFIG_COUNT": "2",
        "GIT_CONFIG_KEY_0": f"url.file://{repo}.insteadOf",
        "GIT_CONFIG_VALUE_0": GITHUB,
        "GIT_CONFIG_KEY_1": f"url.file://{repo}.insteadOf",
        "GIT_CONFIG_VALUE_1": f"{GITHUB}.git",
    }


def validated(folder: Path, env: dict[str, str], yaml: str) -> str:
    """Return the whole config ESPHome makes of the YAML."""
    config = folder / "test.yaml"
    config.write_text(yaml, encoding="utf-8")
    result = subprocess.run(
        (sys.executable, "-m", "esphome", "config", str(config)),
        env=env,
        check=False,
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    return result.stdout


def checkouts(folder: Path, kind: str) -> int:
    """How many times ESPHome cloned the repository for this."""
    return len(list((folder / ".esphome" / kind).glob("*/.git")))


def test_one_setting_builds_a_release(tmp_path: Path, github: dict[str, str]) -> None:
    config = validated(
        tmp_path,
        github,
        """
substitutions:
  ratgdo_ref: v1
packages:
  ratgdo: github://ratgdo/esphome-ratgdo/v32board.yaml@${ratgdo_ref}
""",
    )
    assert MAIN_MARK not in config
    assert " ref: v1\n" in config
    assert " ref: main\n" not in config
    assert checkouts(tmp_path, "packages") == 1
    assert checkouts(tmp_path, "external_components") == 1


def test_an_adopted_config_still_builds_main(
    tmp_path: Path, github: dict[str, str]
) -> None:
    config = validated(
        tmp_path,
        github,
        """
packages:
  ratgdo: github://ratgdo/esphome-ratgdo/v32board.yaml@main
""",
    )
    assert MAIN_MARK in config
    assert " ref: main\n" in config


def test_a_board_yaml_saved_before_still_builds_main(
    tmp_path: Path, github: dict[str, str]
) -> None:
    """It names main itself and has no ratgdo_ref; the base YAML brings that."""
    board = (ROOT / "static/v32board.yaml").read_text(encoding="utf-8")
    board = board.replace("  ratgdo_ref: main\n", "").replace("${ratgdo_ref}", "main")
    board = board.replace(f"{GITHUB}.git", GITHUB)
    assert "ratgdo_ref" not in board
    config = validated(tmp_path, github, board)
    assert MAIN_MARK in config
    assert " ref: main\n" in config
