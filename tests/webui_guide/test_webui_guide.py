"""The web UI guide explains exactly the entities the board configs create."""

from html.parser import HTMLParser
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).parents[2]
GUIDE = ROOT / "static" / "webui_documentation.html"
ENTITY_PLATFORMS = (
    "binary_sensor",
    "button",
    "cover",
    "light",
    "lock",
    "number",
    "select",
    "sensor",
    "switch",
    "text_sensor",
)


class _Loader(yaml.SafeLoader):
    """Load ESPHome YAML; its tags are not needed here."""


_Loader.add_multi_constructor("!", lambda loader, suffix, node: None)


class _Guide(HTMLParser):
    """Collect the entity names (the text of each dt before its tag) and local files."""

    def __init__(self) -> None:
        super().__init__()
        self.names: list[str] = []
        self.files: set[str] = set()
        self._in_name = False

    def handle_starttag(self, tag: str, attrs: list[tuple[str, str | None]]) -> None:
        self._in_name = tag == "dt"
        for name, target in attrs:
            if name in ("src", "srcset") and target:
                self.files.add(target)

    def handle_data(self, data: str) -> None:
        if self._in_name:
            self.names.append(data.strip())
            self._in_name = False


def _entity_names() -> set[str]:
    names: set[str] = set()
    for path in ROOT.glob("*.yaml"):
        if not path.name.startswith(("base", "v2", "v32")):
            continue
        config = yaml.load(path.read_text(encoding="utf-8"), Loader=_Loader)
        shows_internal = (config.get("web_server") or {}).get("include_internal")
        for platform in ENTITY_PLATFORMS:
            for entity in config.get(platform) or []:
                # The base files' internal entities show on the disco, which includes them
                hidden = entity.get("internal") and not (
                    shows_internal or path.name.startswith("base")
                )
                if "name" in entity and not hidden:
                    names.add(entity["name"])
    return names


def _guide() -> _Guide:
    guide = _Guide()
    guide.feed(GUIDE.read_text(encoding="utf-8"))
    return guide


PAGE = _guide()


def test_guide_explains_every_entity() -> None:
    assert _entity_names() - set(PAGE.names) == set()


def test_guide_has_no_removed_entity() -> None:
    assert set(PAGE.names) - _entity_names() == set()


def test_guide_explains_each_entity_once() -> None:
    assert len(PAGE.names) == len(set(PAGE.names))


@pytest.mark.parametrize("target", sorted(PAGE.files))
def test_local_files_exist(target: str) -> None:
    assert (ROOT / "static" / target).is_file()
