"""Tests for the step of .github/workflows/build.yml that tells whether a PR needs the board builds."""

from pathlib import Path
import re
import subprocess

import pytest
import yaml

BUILD = Path(__file__).parents[2] / ".github" / "workflows" / "build.yml"
JOBS = yaml.safe_load(BUILD.read_text())["jobs"]
# The files of this repository that the steps of the board jobs name, but the one only main uses
USED = set(
    re.findall(
        r"(?:scripts|\.github)/[\w./-]+\w", str([JOBS["clang-tidy"], JOBS["build"]])
    )
) - {"scripts/set_release_version.py"}
GIT = ("git", "-c", "user.name=t", "-c", "user.email=t@example.com")


@pytest.fixture
def look(tmp_path: Path):
    """Run the step on a commit that changes this file; return what it puts out."""

    def run(changed: str, event: str = "pull_request") -> str:
        file = tmp_path / changed
        file.parent.mkdir(parents=True, exist_ok=True)
        file.touch()
        output = tmp_path / "output"
        output.touch()
        for args in (
            ("init", "--quiet"),
            ("commit", "--quiet", "--allow-empty", "-m", "Base"),
            ("add", "--", changed),
            ("commit", "--quiet", "-m", "Change"),
        ):
            subprocess.run((*GIT, *args), cwd=tmp_path, check=True)
        _, step = JOBS["changes"]["steps"]
        subprocess.run(
            ("bash", "-e", "-c", step["run"]),
            cwd=tmp_path,
            env={"GITHUB_EVENT_NAME": event, "GITHUB_OUTPUT": str(output)},
            check=True,
        )
        return output.read_text()

    return run


@pytest.mark.parametrize(
    "changed",
    [
        "components/ratgdo/ratgdo.cpp",
        "base.yaml",
        "static/v25iboard.yaml",
        "requirements-test.txt",
        ".clang-tidy",
        ".github/workflows/build.yml",
        ".github/actions/ccache/action.yml",
        *sorted(USED),
    ],
)
def test_a_pull_request_that_builds_the_boards(look, changed: str) -> None:
    assert look(changed) == "firmware=true\n"


@pytest.mark.parametrize(
    "changed",
    [
        "README.md",
        "docs/index.yaml",
        "static/index.html",
        "tests/door_control/door.py",
        ".agents/skills/hardware-test/templates/door.yaml",
        ".pre-commit-config.yaml",
        ".github/workflows/lint.yml",
        "scripts/release_notes.py",
    ],
)
def test_a_pull_request_that_does_not(look, changed: str) -> None:
    assert look(changed) == ""


def test_main_always_builds_them(look) -> None:
    assert look("README.md", event="push") == "firmware=true\n"
