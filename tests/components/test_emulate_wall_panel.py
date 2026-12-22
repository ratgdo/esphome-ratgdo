"""Tests for emulate_wall_panel and the force_emulate option it replaces."""

from pathlib import Path

import pytest

from components.ratgdo import translate_force_emulate

from .conftest import HUB_YAML, defines, generate_cpp

SECPLUS1 = HUB_YAML + "  protocol: secplusv1\n"
ALWAYS = "RATGDO_FORCE_WALL_PANEL_EMULATION"
NEVER = "RATGDO_NO_WALL_PANEL_EMULATION"


@pytest.mark.parametrize(
    ("option", "expected"),
    [
        ("", set()),
        ("  emulate_wall_panel: auto\n", set()),
        ("  emulate_wall_panel: always\n", {ALWAYS}),
        ("  emulate_wall_panel: never\n", {NEVER}),
        ("  force_emulate: true\n", {ALWAYS}),
        ("  force_emulate: true\n  emulate_wall_panel: ALWAYS\n", {ALWAYS}),
        ("  force_emulate: false\n", set()),
        ("  force_emulate: false\n  emulate_wall_panel: never\n", {NEVER}),
    ],
)
def test_the_option_picks_the_define(
    tmp_path: Path, option: str, expected: set[str]
) -> None:
    generate_cpp(tmp_path, SECPLUS1 + option)
    assert {ALWAYS, NEVER} & defines().keys() == expected


@pytest.mark.parametrize(
    ("yaml", "error"),
    [
        (HUB_YAML + "  emulate_wall_panel: never\n", "only valid with protocol"),
        (HUB_YAML + "  force_emulate: true\n", "only valid with protocol"),
        (SECPLUS1 + "  emulate_wall_panel: maybe\n", "Unknown value 'maybe'"),
        (
            SECPLUS1 + "  force_emulate: true\n  emulate_wall_panel: never\n",
            "force_emulate contradicts emulate_wall_panel",
        ),
    ],
)
def test_wrong_options_are_refused(
    tmp_path: Path, capsys: pytest.CaptureFixture[str], yaml: str, error: str
) -> None:
    with pytest.raises(AssertionError, match="failed validation"):
        generate_cpp(tmp_path, yaml)
    assert error in capsys.readouterr().out


def test_force_emulate_is_deprecated(caplog: pytest.LogCaptureFixture) -> None:
    config = {"force_emulate": True}
    assert translate_force_emulate(config) == {"emulate_wall_panel": "always"}
    assert config == {"force_emulate": True}
    assert "use emulate_wall_panel: always instead" in caplog.text


def test_force_emulate_false_is_only_to_be_removed(
    caplog: pytest.LogCaptureFixture,
) -> None:
    config = {"force_emulate": False, "emulate_wall_panel": "never"}
    assert translate_force_emulate(config) == {"emulate_wall_panel": "never"}
    assert caplog.messages == [
        "force_emulate is deprecated and works until the end of 2027; remove it"
    ]
