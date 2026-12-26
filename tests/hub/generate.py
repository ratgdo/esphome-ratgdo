"""Runs `esphome compile --only-generate` for the config in argv[1], and writes what the generated code
needs to compile, which ESPHome itself only keeps in memory, to the JSON file in argv[2]."""

import json
from pathlib import Path
import sys

from esphome.__main__ import run_esphome
from esphome.core import CORE
from esphome.loader import ComponentManifest

# The beeper needs an ESP32 only for the PWM output it plays on, which the tests replace
dependencies = ComponentManifest.dependencies.fget
ComponentManifest.dependencies = property(
    lambda component: [
        name
        for name in dependencies(component)
        if (component.package, name) != ("esphome.components.ratgdo.output", "esp32")
    ]
)

config, needs = sys.argv[1:]
if code := run_esphome(["esphome", "compile", "--only-generate", config]):
    sys.exit(code)
Path(needs).write_text(
    json.dumps(
        {
            "flags": sorted(CORE.build_flags),
            "libraries": [
                library.repository for library in CORE.platformio_libraries.values()
            ],
        }
    ),
    encoding="utf-8",
)
