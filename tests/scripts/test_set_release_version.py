"""Tests for scripts/set_release_version.py."""

from pathlib import Path

import pytest
import yaml

from scripts.set_release_version import main, set_release_version

ROOT = Path(__file__).parents[2]
BOARDS = sorted(ROOT.glob("v*.yaml"))


class _Loader(yaml.SafeLoader):
    """Reads the board YAMLs; ESPHome's own tags are not needed."""


_Loader.add_multi_constructor("!", lambda loader, suffix, node: None)


@pytest.mark.parametrize("board", BOARDS, ids=lambda p: p.stem)
def test_every_board_gets_the_release(board: Path) -> None:
    before = yaml.load(board.read_text(encoding="utf-8"), _Loader)
    after = yaml.load(
        set_release_version(board.read_text(encoding="utf-8"), "3038"), _Loader
    )
    assert after["esphome"].pop("comment") == "Release v3038"
    assert after["esphome"]["project"].pop("version") == "3038"
    before["esphome"]["project"].pop("version")
    assert after == before


def test_main_updates_the_boards_and_nothing_else(tmp_path: Path) -> None:
    (tmp_path / "v1.yaml").write_text(BOARDS[0].read_text())
    (tmp_path / "base.yaml").write_text("esphome:\n")
    main(tmp_path, "7")
    assert 'version: "7"' in (tmp_path / "v1.yaml").read_text()
    assert (tmp_path / "base.yaml").read_text() == "esphome:\n"


def test_a_board_without_a_project_version_fails() -> None:
    with pytest.raises(ValueError, match="found 0"):
        set_release_version("esphome:\n  name: x\n", "1")


@pytest.mark.parametrize("release", ["", "v3038", '1"'])
def test_a_wrong_release_number_fails(tmp_path: Path, release: str) -> None:
    with pytest.raises(ValueError, match="not a release number"):
        main(tmp_path, release)


def test_no_boards_fails(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="no board YAMLs"):
        main(tmp_path, "1")
