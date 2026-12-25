"""Security+ 1.0's transmit queue has a place for each byte that can wait at once, however fast the commands
come and however long the bus is busy."""

from __future__ import annotations

from functools import partial
from random import Random

import pytest

from .door import Door
from .test_secplus1_press_order import DOOR_PRESS, LOCK_PRESS

FULL = "Queue full"
PLACES = 9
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
    sp1.opener("CLOSED").light_off_and_locked()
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
    sp1.light_off_and_locked()
    mark = sp1.mark()
    sp1.toggle_lock().toggle().run(400)
    assert sp1.sent(mark) == [LOCK_PRESS, DOOR_PRESS]
