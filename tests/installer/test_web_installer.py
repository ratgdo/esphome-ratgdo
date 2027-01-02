"""The web installer page only offers firmware that CI builds."""

from html.parser import HTMLParser
from itertools import product
from pathlib import Path

import pytest
import yaml

from scripts.older_firmware import NOT_OFFERED

ROOT = Path(__file__).parents[2]
STATIC = ROOT / "static"
# As in the page
ESP32_BOOT_OFFSET = 0x1000
ESP32_APP_OFFSET = 0x10000


class _Page(HTMLParser):
    """Collect the page's inputs and the local files it shows or links to."""

    def __init__(self) -> None:
        super().__init__()
        self.inputs: list[dict[str, str | None]] = []
        self.files: set[str] = set()

    def handle_starttag(self, tag: str, attrs: list[tuple[str, str | None]]) -> None:
        values = dict(attrs)
        if tag == "input":
            self.inputs.append(values)
        for name in ("src", "href"):
            if (target := values.get(name)) and ":" not in target:
                self.files.add(target)


def _load() -> _Page:
    page = _Page()
    page.feed((STATIC / "index.html").read_text(encoding="utf-8"))
    return page


PAGE = _load()
BOARDS = [i for i in PAGE.inputs if i.get("name") == "hardware"]
PROTOCOLS = [i["value"] for i in PAGE.inputs if i.get("name") == "protocol"]


def _offered() -> list[str]:
    """Return the manifest of every choice the page allows, named as its script does."""
    return [
        f"{board['value']}{'' if protocol == 'secplusv2' else f'_{protocol}'}{encoder}"
        "-manifest.json"
        for board in BOARDS
        for protocol, encoder in product(
            board["data-protocols"].split(),
            ("", "_enc") if "data-encoder" in board else ("",),
        )
    ]


def _built() -> set[str]:
    workflow = yaml.safe_load(
        (ROOT / ".github/workflows/build.yml").read_text(encoding="utf-8")
    )
    matrix = workflow["jobs"]["build"]["strategy"]["matrix"]["firmware"]
    return {firmware["manifest_filename"] for firmware in matrix}


@pytest.mark.parametrize("manifest", _offered())
def test_offered_firmware_is_built(manifest: str) -> None:
    assert manifest in _built()


def test_every_current_board_firmware_is_offered() -> None:
    current = {m for m in _built() if m.startswith(("v32", "v25i"))}
    assert current <= set(_offered())


@pytest.mark.parametrize("board", BOARDS, ids=lambda board: board["value"])
def test_board_protocols_are_on_the_page(board: dict[str, str | None]) -> None:
    assert set(board["data-protocols"].split()) <= set(PROTOCOLS)


@pytest.mark.parametrize("manifest", _offered())
def test_site_keeps_older_firmware_for_every_choice(manifest: str) -> None:
    assert NOT_OFFERED not in manifest.replace("_", "-")


def test_esp32_boot_image_goes_up_to_the_firmware() -> None:
    """An older release's firmware follows it at ESP32_APP_OFFSET in the page."""
    boot = (STATIC / "esp32_boot.bin").read_bytes()
    assert ESP32_BOOT_OFFSET + len(boot) == ESP32_APP_OFFSET
    assert boot.startswith(b"\xe9\x03\x02\x20")  # bootloader: DIO, 4 MB at 40 MHz
    partitions = boot[0x8000 - ESP32_BOOT_OFFSET :]
    app0 = partitions[partitions.index(b"app0") - 12 :]
    assert int.from_bytes(app0[4:8], "little") == ESP32_APP_OFFSET
    # Blank OTA data, so the board starts app0
    assert set(boot[0x9000 - ESP32_BOOT_OFFSET :]) == {0xFF}


@pytest.mark.parametrize("target", sorted(PAGE.files))
def test_local_files_exist(target: str) -> None:
    assert (STATIC / target).is_file()


@pytest.mark.parametrize("board", BOARDS, ids=lambda board: board["value"])
def test_board_has_its_own_wiring_diagram(board: dict[str, str | None]) -> None:
    name = board.get("data-diagram") or board["value"]
    assert (STATIC / "wiring_diagrams" / f"{name}_secplus.png").is_file()


def test_every_wiring_diagram_has_a_small_copy() -> None:
    diagrams = STATIC / "wiring_diagrams"
    originals = {path.stem for path in diagrams.glob("*.png")}
    assert {path.stem for path in diagrams.glob("*.webp")} == originals


@pytest.mark.parametrize(
    "wiring", ["secplus", "secplus_enc", "drycontact", "drycontact_enc"]
)
def test_fallback_wiring_diagram_exists(wiring: str) -> None:
    assert (STATIC / "wiring_diagrams" / f"v32disco_{wiring}.png").is_file()
