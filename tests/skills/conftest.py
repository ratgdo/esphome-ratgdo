"""The hardware-test skill's scripts run standalone from their own directory; make them importable."""

from pathlib import Path
import sys

SCRIPTS = (
    Path(__file__).parent.parent.parent
    / ".agents"
    / "skills"
    / "hardware-test"
    / "scripts"
)
sys.path.insert(0, str(SCRIPTS))
