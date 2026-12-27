"""Tests for the boards that the jobs of .github/workflows/build.yml compile."""

from pathlib import Path
import re

import yaml

ROOT = Path(__file__).parents[2]
JOBS = yaml.safe_load((ROOT / ".github/workflows/build.yml").read_text())["jobs"]
MATRIX = JOBS["build"]["strategy"]["matrix"]
CLANG_TIDY = set(JOBS["clang-tidy"]["strategy"]["matrix"]["board"])
MAIN = {Path(board["file"]).stem for board in MATRIX["firmware"]}
PULL_REQUEST = {
    Path(board["file"]).stem for board in MATRIX["firmware"] if "main_only" not in board
}


def chip_and_base(board: str) -> tuple[str, str]:
    """Its chip, and its base YAML, which stands for the protocol with or without an encoder."""
    text = (ROOT / f"{board}.yaml").read_text()
    chip = re.search(r"^(esp32|esp8266):", text, re.MULTILINE)[1]
    return chip, re.search(r"files: \[(base\w*)\.yaml\]", text)[1]


def model(board: str) -> str:
    return re.sub(r"(_secplusv1|_drycontact)?(_enc)?$", "", board)


def test_clang_tidy_checks_each_kind_of_board() -> None:
    """Each protocol with and without an encoder, and each protocol on each chip."""

    def kinds(boards: set[str]) -> set[str | tuple[str, str]]:
        pairs = set(map(chip_and_base, boards))
        return {base for _, base in pairs} | {
            (chip, base.removesuffix("_enc")) for chip, base in pairs
        }

    assert kinds(CLANG_TIDY) == kinds(MAIN)


def test_a_pull_request_compiles_each_kind_of_board() -> None:
    """Each model, and each protocol with and without an encoder on each chip."""
    compiled = PULL_REQUEST | CLANG_TIDY
    assert set(map(model, compiled)) == set(map(model, MAIN))
    assert set(map(chip_and_base, compiled)) == set(map(chip_and_base, MAIN))


def test_a_pull_request_builds_no_board_that_clang_tidy_compiles() -> None:
    assert not PULL_REQUEST & CLANG_TIDY


def test_only_a_pull_request_leaves_boards_out() -> None:
    """A release needs them all."""
    assert MATRIX["exclude"] == (
        "${{ fromJSON(github.event_name == 'pull_request'"
        """ && '[{"firmware":{"main_only":true}}]' || '[]') }}"""
    )
