"""Tests for the script that runs ESPHome's own code rules on the component."""

from pathlib import Path
import subprocess
import sys

from esphome.const import __version__
import pytest

from scripts import esphome_lint

# Stands in for ESPHome's script: a rule that every file breaks but the ones left out
CI_CUSTOM = """
from fnmatch import fnmatch
import subprocess
import sys

def lint_log_in_header(): pass

CHECK = {"func": lint_log_in_header, "exclude": []}
LINT_CONTENT_CHECKS = [CHECK]

def main():
    files = subprocess.run(
        ("git", "ls-files", sys.argv[1].strip("^")), capture_output=True, text=True, check=True
    ).stdout.split()
    broken = [f for f in files if not any(fnmatch(f, e) for e in CHECK["exclude"])]
    print(*broken, sep="\\n")
    return len(broken)
"""


@pytest.fixture(autouse=True)
def restore(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    """Put back what the script changes for ESPHome's."""
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(sys, "path", [*sys.path])
    # Set first, so that what the test imports under this name goes too
    monkeypatch.setitem(sys.modules, "ci-custom", None)
    monkeypatch.delitem(sys.modules, "ci-custom")
    monkeypatch.setattr(sys, "argv", ["esphome_lint.py"])


def fake_esphome(target: Path) -> None:
    subprocess.run(("git", "init", "--quiet", target), check=True)
    (target / "script").mkdir()
    (target / "script/ci-custom.py").write_text(CI_CUSTOM)


def test_the_rules_run_on_the_component(
    monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.setattr(esphome_lint, "download", fake_esphome)
    assert esphome_lint.main() > 0
    files = capsys.readouterr().out.splitlines()
    assert "esphome/components/ratgdo/ratgdo.h" in files
    assert "esphome/components/ratgdo/door_control_impl.h" not in files
    assert not [file for file in files if "__pycache__" in file]


def test_download_gets_the_installed_release(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    origin = tmp_path / "origin"
    fake_esphome(origin)
    git = ("git", "-c", "user.name=t", "-c", "user.email=t@example.com")
    subprocess.run((*git, "add", "."), cwd=origin, check=True)
    subprocess.run((*git, "commit", "--quiet", "-m", "a"), cwd=origin, check=True)
    subprocess.run((*git, "tag", __version__), cwd=origin, check=True)
    monkeypatch.setattr(esphome_lint, "REPO", origin.as_uri())
    esphome_lint.download(tmp_path / "copy")
    assert (tmp_path / "copy/script/ci-custom.py").read_text() == CI_CUSTOM
