"""Security+ 1.0's transmit queue has a place for each byte that can wait at once, however fast the commands
come and however long the bus is busy."""

from __future__ import annotations

from functools import partial
from random import Random

import pytest

from .door import Door
from .test_secplus1_press_order import DOOR_PRESS, LIGHT_PRESS, LOCK_PRESS

FULL = "Queue full"
PLACES = 9
PRESSES = {DOOR_PRESS, LIGHT_PRESS, LOCK_PRESS}
# What a user and the bus do to it; the door presses come often, for their queries
STEPS = [
    Door.toggle,
    Door.toggle,
    Door.toggle_lock,
    Door.toggle_light,
    *(partial(Door.run, ms=ms) for ms in (1, 50, 200, 210, 500)),
    *(partial(Door.run, ms=ms, busy=True) for ms in (100, 700)),
]


@pytest.mark.parametrize("seed", range(4))
def test_no_order_of_commands_fills_the_queue(sp1: Door, seed: int) -> None:
    sp1.opener("CLOSED").other_status()
    for step in Random(seed).choices(STEPS, k=4000):
        step(sp1)
    assert not sp1.logs(FULL)


def test_a_full_queue_drops_the_new_byte_and_sends_the_rest(sp1: Door) -> None:
    for _ in range(PLACES):
        sp1.enqueue(0x38)
    assert not sp1.logs(FULL)
    sp1.enqueue(0x39)
    assert sp1.log_texts(FULL) == ["W Queue full, dropping 0x39"]
    mark = sp1.mark()
    sp1.run(5000)
    assert sp1.sent(mark) == ["38"] * PLACES


def test_bytes_due_together_go_out_in_the_order_given(sp1: Door) -> None:
    sp1.other_status()
    mark = sp1.mark()
    sp1.toggle_lock().toggle().run(400)
    assert sp1.sent(mark) == [LOCK_PRESS, DOOR_PRESS]


def _called_off(sp1: Door, light_presses: int) -> list[str]:
    """The presses sent after a lock, a light and a door press and more light presses, all while the bus is busy."""
    sp1.other_status()
    mark = sp1.mark()
    sp1.toggle_lock().toggle_light().toggle().run(50, busy=True)
    for _ in range(light_presses):
        sp1.toggle_light().run(50, busy=True)
    sp1.run(3000)
    return [byte for byte in sp1.sent(mark) if byte in PRESSES]


def test_a_press_called_off_leaves_the_others_in_their_order(sp1: Door) -> None:
    assert _called_off(sp1, light_presses=1) == [LOCK_PRESS, DOOR_PRESS]


def test_a_press_called_off_and_asked_for_again_goes_out_once(sp1: Door) -> None:
    assert _called_off(sp1, light_presses=2) == [LOCK_PRESS, DOOR_PRESS, LIGHT_PRESS]
