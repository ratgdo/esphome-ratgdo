"""Tests for the project version of a ratgdo built from a YAML instead of a release."""

from pathlib import Path
import re
import subprocess

from esphome import final_validate
import pytest

from components.ratgdo import BOARD_VERSIONS, set_project_version, source_commit

from .conftest import HUB_YAML, defines, generate_cpp

ROOT = Path(__file__).parents[2]


def project_yaml(name: str, version: str, extra: str = "") -> str:
    """Return the hub's YAML with a project."""
    return HUB_YAML.replace(
        "  name: test\n",
        f'  name: test\n  project:\n    name: {name}\n    version: "{version}"\n{extra}',
        1,
    )


@pytest.fixture
def git_repo(tmp_path):
    """Make a repository with one commit and this origin; return its path."""

    def make(origin: str) -> Path:
        for args in (
            ("init",),
            ("remote", "add", "origin", origin),
            ("-c", "user.name=t", "-c", "user.email=t@example.com")
            + ("commit", "--allow-empty", "-m", "One"),
        ):
            subprocess.run(
                ("git", *args), cwd=tmp_path, check=True, capture_output=True
            )
        return tmp_path

    return make


@pytest.mark.parametrize(
    "board", sorted(ROOT.glob("static/v*.yaml")), ids=lambda p: p.stem
)
def test_every_board_version_is_known(board: Path) -> None:
    version = re.search(
        r'^  project:\n    name: \S+\n    version: "(.*)"$',
        board.read_text(encoding="utf-8"),
        re.MULTILINE,
    )
    assert version[1] in BOARD_VERSIONS


@pytest.mark.parametrize(
    "origin",
    [
        "https://github.com/ratgdo/esphome-ratgdo",
        "git@github.com:someone/esphome-ratgdo.git",
    ],
)
def test_source_commit(git_repo, origin: str) -> None:
    assert re.fullmatch("[0-9a-f]{8}", source_commit(git_repo(origin)))


@pytest.mark.parametrize(
    "name", ["config", "esphome-ratgdo-config", "my-esphome-ratgdo"]
)
def test_no_commit_from_another_repository(git_repo, name: str) -> None:
    assert source_commit(git_repo(f"https://github.com/someone/{name}")) is None


def test_no_commit_without_a_repository(tmp_path) -> None:
    assert source_commit(tmp_path) is None


@pytest.mark.parametrize("name", ["ratgdo.esphome", "ratgdo.v32board_secplus2"])
def test_a_board_version_becomes_the_commit(tmp_path, monkeypatch, name: str) -> None:
    monkeypatch.setattr("esphome.git.run_git_command", fake_git)
    generate_cpp(tmp_path, project_yaml(name, "2.0"))
    assert defines()["ESPHOME_PROJECT_VERSION"] == '"0123abcd"'
    assert defines()["ESPHOME_PROJECT_VERSION_30"] == '"0123abcd"'


def test_a_board_version_stays_outside_a_ratgdo_checkout(tmp_path, monkeypatch) -> None:
    monkeypatch.setattr(
        "esphome.git.run_git_command",
        lambda cmd, **_: "https://github.com/someone/config",
    )
    generate_cpp(tmp_path, project_yaml("ratgdo.esphome", "2.0"))
    assert defines()["ESPHOME_PROJECT_VERSION"] == '"2.0"'


def fake_git(cmd: list[str], **_) -> str:
    """Answer as a ratgdo checkout does."""
    return {
        "remote": "https://github.com/ratgdo/esphome-ratgdo",
        "rev-parse": "0123abcd",
    }[cmd[1]]


@pytest.mark.parametrize(
    ("name", "version", "extra"),
    [
        ("ratgdo.v32board_secplus2", "3125", ""),
        ("ratgdo.esphome", "1.4", ""),
        ("someone.garage", "2.0", ""),
        ("ratgdo.esphome", "2.0", "    on_update:\n      - logger.log: updated\n"),
    ],
    ids=["release", "own-version", "own-project", "on_update"],
)
def test_other_versions_stay(
    tmp_path, monkeypatch, name: str, version: str, extra: str
) -> None:
    monkeypatch.setattr("esphome.git.run_git_command", fake_git)
    generate_cpp(tmp_path, project_yaml(name, version, extra))
    assert defines()["ESPHOME_PROJECT_VERSION"] == f'"{version}"'


def test_downgrade_protection_keeps_the_version(monkeypatch) -> None:
    monkeypatch.setattr("esphome.git.run_git_command", fake_git)
    project = {"name": "ratgdo.esphome", "version": "2.0"}
    advanced = {"enable_ota_downgrade_protection": True}
    final_validate.full_config.get().update(
        {
            "esphome": {"project": project},
            "esp32": {"framework": {"advanced": advanced}},
        }
    )
    set_project_version(ROOT)
    assert project["version"] == "2.0"


def test_no_project_is_fine(tmp_path) -> None:
    generate_cpp(tmp_path, HUB_YAML)
    assert "ESPHOME_PROJECT_VERSION" not in defines()
