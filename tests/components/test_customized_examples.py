"""Tests for the example YAMLs users copy from static/customized_examples."""

from pathlib import Path
import shutil

import pytest

from scripts import update_refs_for_ci

from .conftest import generate_cpp

ROOT = Path(__file__).parents[2]
EXAMPLES = sorted((ROOT / "static/customized_examples").glob("*.yaml"))


@pytest.mark.parametrize("example", EXAMPLES, ids=lambda p: p.stem)
def test_example_generates_code(
    example: Path, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """It validates with the component and the base YAML of this checkout, not those on GitHub."""
    for source in (example, *ROOT.glob("base*.yaml")):
        shutil.copy(source, tmp_path)
    (tmp_path / "components").symlink_to(ROOT / "components")
    monkeypatch.setenv("GITHUB_ACTIONS", "true")
    monkeypatch.setenv("GITHUB_WORKSPACE", str(tmp_path))
    update_refs_for_ci.main()

    yaml = (tmp_path / example.name).read_text()
    assert f"  - !include {tmp_path}/base" in yaml, "still the base YAML on GitHub"
    for base in tmp_path.glob("base*.yaml"):
        source = base.read_text(encoding="utf-8")
        assert f"path: {tmp_path}/components" in source, "still the component on GitHub"
    generate_cpp(tmp_path, yaml)
