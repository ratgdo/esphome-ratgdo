#!/usr/bin/env python3
"""Check the component with ESPHome's own code rules, its script/ci-custom.py.

The rules expect the component inside ESPHome's repository, so this puts a copy of it in a
download of the installed version and runs them there. The paths they print start with esphome/.
"""

import importlib
import os
from pathlib import Path
import shutil
import sys
import tempfile

from esphome.const import __version__
from esphome.git import run_git_command

REPO = "https://github.com/esphome/esphome"
COMPONENT = Path("components/ratgdo")
# The _impl.h files hold the templates that one .cpp file compiles, common.h and macros.h macros
# that log where they are used
MAY_LOG = ("*_impl.h", "common.h", "macros.h")


def download(target: Path) -> None:
    """Get the repository of the installed ESPHome."""
    # A release is a tag, and git has advice about checking those out
    options = ["--quiet", "--depth=1", "-c", "advice.detachedHead=false"]
    run_git_command(
        ["git", "clone", *options, f"--branch={__version__}", REPO, str(target)],
        network=True,
        retry_cleanup=target,
    )


def add_component(source: Path, esphome: Path) -> None:
    """Put the component where ESPHome has its own; the rules read only files git knows."""
    target = esphome / "esphome" / COMPONENT
    shutil.copytree(
        source / COMPONENT, target, ignore=shutil.ignore_patterns("__pycache__")
    )
    run_git_command(["git", "add", "--", str(target)], cwd=esphome)


def run_rules(esphome: Path) -> int:
    """Run ESPHome's rules on the component and return how many files break one."""
    os.chdir(esphome)
    sys.path.insert(0, str(esphome / "script"))
    ci_custom = importlib.import_module("ci-custom")
    rules = {check["func"].__name__: check for check in ci_custom.LINT_CONTENT_CHECKS}
    rules["lint_log_in_header"]["exclude"] += [
        f"esphome/{COMPONENT.as_posix()}/{name}" for name in MAY_LOG
    ]
    sys.argv[1:] = [f"^esphome/{COMPONENT.as_posix()}/"]
    return ci_custom.main()


def main() -> int:
    """Check the component of this checkout."""
    with tempfile.TemporaryDirectory() as folder:
        esphome = Path(folder).resolve() / "esphome"
        download(esphome)
        add_component(Path(__file__).resolve().parents[1], esphome)
        return run_rules(esphome)


if __name__ == "__main__":
    sys.exit(main())
