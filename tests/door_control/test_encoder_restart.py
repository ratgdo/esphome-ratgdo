"""A restart with the door stopped partway, both ends learned: ratgdo starts from the count it saved
at that stop, on dry contact and both Security+ versions, normal and reversed (#925).

The door is a real one: it slows into its ends (soft stop), and does not move over the restart.
"""

from __future__ import annotations

from collections.abc import Callable
import ctypes

import pytest

from .door import Door, known_bug, saved_calibration, set_up

UP = pytest.mark.parametrize("up", [+1, -1], ids=["normal", "reversed"])
SECPLUS = pytest.mark.parametrize("variant", ["secplus1_enc", "secplus2_enc"])
# Longer than the stopped watchdog can wait
AT_REST_MS = 12000
STOPPED_AT = 42  # steps from the closed end, of 100


@pytest.fixture
def boot(
    request: pytest.FixtureRequest, door_lib: Callable[[str], ctypes.CDLL]
) -> Callable[[str], Door]:
    def start(variant: str) -> Door:
        d = Door(door_lib(variant))
        request.addfinalizer(d.close_handle)
        return d

    return start


def _closed(d: Door, up: int) -> Door:
    """A door at rest at its closed end, both ends learned: counts 0 and 100."""
    reverse = up < 0
    d.reverse(reverse)
    return d.calibrated(at=100 if reverse else 0, reverse=reverse)


def _restart(new: Door, old: Door) -> Door:
    """new boots from the last calibration old saved."""
    minimum, maximum, last, min_cal, max_cal = saved_calibration(
        old.since(0, "save")[-1]
    )
    return new.load_saved(minimum, maximum, last, min_cal, max_cal)


def _encoder_reverse(d: Door, up: int) -> Door:
    """Dry contact's switch, which ESPHome restores at boot."""
    return d.reverse(up < 0)


def _dry_full_moves_then_partway(d: Door, up: int) -> None:
    _closed(d, up).soft_stop_steps(100, up).wait(AT_REST_MS)
    d.soft_stop_steps(100, -up).wait(AT_REST_MS)
    d.steps(STOPPED_AT, up, 150).wait(AT_REST_MS)
    assert (d.state, d.door_position) == ("STOPPED", 0.42), d.trace()


def _secplus_full_moves_then_partway(d: Door, up: int) -> None:
    _closed(d, up).received("CLOSED").wait(1000)
    d.received("OPENING").wait(300).soft_stop_steps(100, up).received("OPEN")
    d.wait(AT_REST_MS).received("CLOSING").wait(300).soft_stop_steps(100, -up)
    d.received("CLOSED").wait(AT_REST_MS)
    d.received("OPENING").wait(300).steps(STOPPED_AT, up, 150).received("STOPPED")
    d.wait(AT_REST_MS)
    set_up(d, (d.state, d.door_position) == ("STOPPED", 0.42))


@UP
def test_dry_contact_restart_partway_keeps_the_position(
    boot: Callable[[str], Door], up: int
) -> None:
    before = boot("drycontact_enc")
    _dry_full_moves_then_partway(before, up)
    d = _restart(_encoder_reverse(boot("drycontact_enc"), up), before)
    assert (d.state, d.door_position) == ("STOPPED", 0.42), d.trace()


@UP
def test_dry_contact_restart_partway_keeps_the_ends(
    boot: Callable[[str], Door], up: int
) -> None:
    """The next full moves after it end where the ends were learned."""
    before = boot("drycontact_enc")
    _dry_full_moves_then_partway(before, up)
    d = _restart(_encoder_reverse(boot("drycontact_enc"), up), before)
    d.soft_stop_steps(100 - STOPPED_AT, up).wait(AT_REST_MS)
    assert d.state == "OPEN", d.trace()
    d.soft_stop_steps(100, -up).wait(AT_REST_MS)
    assert d.state == "CLOSED", d.trace()
    assert d.calibration[:2] == (0, 100), d.trace()


@pytest.mark.parametrize(
    ("variant", "up"),
    [
        pytest.param("secplus1_enc", +1, id="secplus1_enc-normal"),
        pytest.param(
            "secplus1_enc",
            -1,
            id="secplus1_enc-reversed",
            marks=known_bug("Security+ 1.0 forgets the learned direction at a restart"),
        ),
        pytest.param("secplus2_enc", +1, id="secplus2_enc-normal"),
        pytest.param("secplus2_enc", -1, id="secplus2_enc-reversed"),
    ],
)
def test_security_plus_restart_partway_keeps_the_position(
    boot: Callable[[str], Door], variant: str, up: int
) -> None:
    before = boot(variant)
    _secplus_full_moves_then_partway(before, up)
    d = _restart(boot(variant), before)
    d.wait(500).received("STOPPED").wait(1000)
    assert (d.state, d.door_position) == ("STOPPED", 0.42), d.trace()


@UP
@SECPLUS
def test_security_plus_restart_partway_keeps_the_ends(
    boot: Callable[[str], Door], variant: str, up: int
) -> None:
    before = boot(variant)
    _secplus_full_moves_then_partway(before, up)
    d = _restart(boot(variant), before)
    d.wait(500).received("STOPPED").wait(1000)
    d.received("OPENING").wait(300).soft_stop_steps(100 - STOPPED_AT, up)
    d.received("OPEN").wait(AT_REST_MS)
    d.received("CLOSING").wait(300).soft_stop_steps(100, -up)
    d.received("CLOSED").wait(AT_REST_MS)
    assert d.calibration[:2] == (0, 100), d.trace()


@UP
def test_partway_stop_saves_once(boot: Callable[[str], Door], up: int) -> None:
    """One save at the stop, none while the door moves."""
    d = _closed(boot("drycontact_enc"), up)
    m = d.mark()
    d.steps(STOPPED_AT, up, 150)
    assert not d.since(m, "save"), d.trace(m)
    d.wait(AT_REST_MS)
    assert len(d.since(m, "save")) == 1, d.trace(m)
