#!/usr/bin/env python3
"""Put the firmware of earlier releases on the web installer's site, for its release list.

A browser cannot load a release's files from GitHub, which allows no other site to read them, so the
site needs copies. They are compressed, and the oldest releases are left out once the site is full.

A release has only OTA images. On an ESP8266 that is all there is to flash; on an ESP32 a bootloader and
a partition table go in front, from esp32_boot.bin. Its bootloader was built with the oldest release
(v1129, ESPHome 2025.11.0), since an ESP-IDF bootloader starts newer firmware but not older.
"""

import gzip
import json
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import time

from scripts.release_notes import REPO, TAG

ESPHOME_VERSION = re.compile(rb"ESPHome version (\d+\.\d+\.\d+)")
# GitHub allows a Pages site of 1 GB
SITE_LIMIT = 950_000_000
# The page has no choice for these boards
NOT_OFFERED = "-d1-mini-lite-"
ESP32_BOOT = Path(__file__).with_name("esp32_boot.bin")
ESP32_BOOT_OFFSET = 0x1000
ESP32_APP_OFFSET = 0x10000  # where esp32_boot.bin ends
ATTEMPTS = 3
RETRY_WAIT_S = 20


def gh(*args: str) -> str:
    """Run a GitHub CLI command; GitHub sometimes refuses one, so try again."""

    def run() -> str:
        return subprocess.run(
            ["gh", *args], check=True, stdout=subprocess.PIPE, text=True
        ).stdout

    for _ in range(ATTEMPTS - 1):
        try:
            return run()
        except subprocess.CalledProcessError:
            time.sleep(RETRY_WAIT_S)
    return run()


def earlier_releases(newest: int) -> list[dict[str, str]]:
    """Every published release before this one, the latest first."""
    listed = json.loads(
        gh(
            *("release", "list", "--repo", REPO, "--limit", "1000"),
            *("--exclude-drafts", "--exclude-pre-releases"),
            *("--json", "tagName,publishedAt"),
        )
    )
    releases = [
        {"version": match[1], "date": release["publishedAt"][:10]}
        for release in listed
        if (match := TAG.fullmatch(release["tagName"])) and int(match[1]) < newest
    ]
    return sorted(releases, key=lambda release: int(release["version"]), reverse=True)


def full_image(name: str, ota: bytes) -> bytes:
    """What to flash at 0 for a release's OTA image."""
    if name.endswith("-esp8266.ota.bin"):
        return ota
    if name.endswith("-esp32.ota.bin"):
        return b"\xff" * ESP32_BOOT_OFFSET + ESP32_BOOT.read_bytes() + ota
    raise ValueError(f"{name}: no boot image for this chip")


def compress(downloads: Path) -> tuple[dict[str, bytes], str]:
    """A release's firmware by file name, compressed, and the ESPHome version it was built with."""
    firmware = {}
    esphome_version = ""
    for path in sorted(downloads.glob("*.ota.bin")):
        if NOT_OFFERED in path.name:
            continue
        content = path.read_bytes()
        if match := ESPHOME_VERSION.search(content):
            esphome_version = match[1].decode()
        firmware[path.name] = gzip.compress(
            full_image(path.name, content), compresslevel=6, mtime=0
        )
    return firmware, esphome_version


def add_releases(site: Path, newest: int) -> None:
    """Write releases/<version>/<OTA file name>.gz for as many releases as fit, and releases.json."""
    room = SITE_LIMIT - sum(p.stat().st_size for p in site.rglob("*") if p.is_file())
    added = []
    for release in earlier_releases(newest):
        version = release["version"]
        with tempfile.TemporaryDirectory() as downloads:
            gh(
                *("release", "download", f"v{version}", "--repo", REPO),
                *("--pattern", "*.ota.bin", "--dir", downloads, "--clobber"),
            )
            firmware, esphome_version = compress(Path(downloads))
        room -= sum(map(len, firmware.values()))
        if room < 0:
            print(
                f"::warning::The site is full: v{version} and older releases are left out"
            )
            break
        folder = site / "releases" / version
        folder.mkdir(parents=True)
        for name, content in firmware.items():
            (folder / f"{name}.gz").write_bytes(content)
        added.append(
            release | {"esphome_version": esphome_version, "firmware": list(firmware)}
        )
    (site / "releases.json").write_text(json.dumps(added), encoding="utf-8")
    print(f"Added {len(added)} earlier releases, {max(room, 0) / 1e6:.0f} MB to spare")


if __name__ == "__main__":
    add_releases(Path(sys.argv[1]), int(sys.argv[2]))
