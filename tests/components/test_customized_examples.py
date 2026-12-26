"""Tests that the example YAMLs users copy from static/customized_examples still work."""

from pathlib import Path
import shutil

import pytest

from scripts import update_refs_for_ci

from .conftest import generate_cpp

ROOT = Path(__file__).parents[2]
EXAMPLES = sorted((ROOT / "static/customized_examples").glob("*.yaml"))


@pytest.mark.parametrize("example", EXAMPLES, ids=lambda p: p.stem)
def test_example_builds_with_its_party_mode_switch(
    example: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """With the component and the base YAML of this checkout instead of those on GitHub."""
    for source in (example, *ROOT.glob("base*.yaml")):
        shutil.copy(source, tmp_path)
    (tmp_path / "components").symlink_to(ROOT / "components")
    monkeypatch.setenv("GITHUB_ACTIONS", "true")
    monkeypatch.setenv("GITHUB_WORKSPACE", str(tmp_path))
    update_refs_for_ci.main()

    yaml = (tmp_path / example.name).read_text()
    assert f"  - !include {tmp_path}/base" in yaml, "still the base YAML on GitHub"
    assert "party_mode->turn_off()" in generate_cpp(tmp_path, yaml)
