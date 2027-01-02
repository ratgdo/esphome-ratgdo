"""Tests for the script that puts the firmware of earlier releases on the web installer's site."""

import gzip
import json
from pathlib import Path
import subprocess
from unittest.mock import Mock

import pytest

from scripts import older_firmware
from scripts.older_firmware import (
    ESP32_APP_OFFSET,
    ESP32_BOOT,
    ESP32_BOOT_OFFSET,
    add_releases,
    earlier_releases,
    full_image,
    gh,
)

BOARD = "v25iboard-esp8266.ota.bin"
LITE = "v2board-esp8266-d1-mini-lite-esp8266.ota.bin"
CONTENT = b"\xe9 firmware ESPHome version 2026.12.3 compiled on"


@pytest.fixture
def github(monkeypatch: pytest.MonkeyPatch) -> None:
    """Three releases, listed out of order, and a tag that is not a release number."""

    def fake(*args: str) -> str:
        if args[:2] == ("release", "list"):
            return json.dumps(
                [
                    {"tagName": tag, "publishedAt": f"2026-12-{day}T02:11:00Z"}
                    for tag, day in (
                        ("v999", "01"),
                        ("v3107", "22"),
                        ("v3038", "20"),
                        ("x", "02"),
                    )
                ]
            )
        folder = Path(args[args.index("--dir") + 1])
        (folder / BOARD).write_bytes(CONTENT + args[2].encode())
        (folder / LITE).write_bytes(CONTENT)
        return ""

    monkeypatch.setattr(older_firmware, "gh", fake)


def listed(site: Path) -> list[dict[str, object]]:
    return json.loads((site / "releases.json").read_text(encoding="utf-8"))


@pytest.mark.usefixtures("github")
def test_earlier_releases_are_by_number_and_before_this_one() -> None:
    assert earlier_releases(3107) == [
        {"version": "3038", "date": "2026-12-20"},
        {"version": "999", "date": "2026-12-01"},
    ]


@pytest.mark.usefixtures("github")
def test_site_gets_each_release_compressed_and_listed(tmp_path: Path) -> None:
    add_releases(tmp_path, 4000)
    assert [release["version"] for release in listed(tmp_path)] == [
        "3107",
        "3038",
        "999",
    ]
    assert listed(tmp_path)[0] == {
        "version": "3107",
        "date": "2026-12-22",
        "esphome_version": "2026.12.3",
        "firmware": [BOARD],
    }
    copy = tmp_path / "releases" / "3038" / f"{BOARD}.gz"
    assert gzip.decompress(copy.read_bytes()) == CONTENT + b"v3038"


@pytest.mark.usefixtures("github")
def test_boards_the_page_does_not_offer_are_left_out(tmp_path: Path) -> None:
    add_releases(tmp_path, 4000)
    assert not list(tmp_path.rglob("*lite*"))


@pytest.mark.usefixtures("github")
def test_oldest_releases_are_left_out_of_a_full_site(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    size = len(gzip.compress(CONTENT + b"v3107", compresslevel=6, mtime=0))
    (tmp_path / "index.html").write_bytes(bytes(100))
    monkeypatch.setattr(older_firmware, "SITE_LIMIT", 100 + size)
    add_releases(tmp_path, 4000)
    assert [release["version"] for release in listed(tmp_path)] == ["3107"]
    assert [path.name for path in (tmp_path / "releases").iterdir()] == ["3107"]


def test_esp32_image_has_the_boot_part_in_front() -> None:
    image = full_image("v32board-esp32.ota.bin", CONTENT)
    assert image[ESP32_APP_OFFSET:] == CONTENT
    assert image[:ESP32_BOOT_OFFSET] == b"\xff" * ESP32_BOOT_OFFSET
    assert image[ESP32_BOOT_OFFSET:ESP32_APP_OFFSET] == ESP32_BOOT.read_bytes()


def test_esp32_boot_part_starts_the_firmware_behind_it() -> None:
    boot = full_image("v32board-esp32.ota.bin", b"")
    # The bootloader, for 4 MB of flash in DIO mode at 40 MHz
    assert boot[ESP32_BOOT_OFFSET:].startswith(b"\xe9\x03\x02\x20")
    partitions = boot[0x8000:0x9000]
    app0 = partitions[partitions.index(b"app0") - 12 :]
    assert int.from_bytes(app0[4:8], "little") == ESP32_APP_OFFSET
    # Blank OTA data, so the board starts app0
    assert set(boot[0x9000:]) == {0xFF}


def test_a_new_kind_of_chip_needs_its_own_boot_part() -> None:
    with pytest.raises(ValueError, match="no boot image"):
        full_image("v40board-esp32s3.ota.bin", CONTENT)


@pytest.mark.parametrize("failures", [0, 2])
def test_gh_tries_again(monkeypatch: pytest.MonkeyPatch, failures: int) -> None:
    refused = subprocess.CalledProcessError(1, "gh")
    answers = iter([refused] * failures + [subprocess.CompletedProcess("gh", 0, "ok")])
    monkeypatch.setattr(subprocess, "run", Mock(side_effect=answers))
    monkeypatch.setattr(older_firmware.time, "sleep", lambda _: None)
    assert gh("release", "list") == "ok"


def test_gh_gives_up(monkeypatch: pytest.MonkeyPatch) -> None:
    refused = subprocess.CalledProcessError(1, "gh")
    monkeypatch.setattr(subprocess, "run", Mock(side_effect=refused))
    monkeypatch.setattr(older_firmware.time, "sleep", lambda _: None)
    with pytest.raises(subprocess.CalledProcessError):
        gh("release", "list")
