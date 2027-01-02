"""A Security+ 2.0 board with a door encoder, which also sees a door the opener does not move."""

from __future__ import annotations

import ctypes

import pytest

from .firmware import CLOSED, CLOSING, ENCODER_YAML, OPEN, OPENING, secplus_yaml
from .test_encoder import STEP_MS, WHOLE_MOVE
from .test_secplus2 import ANSWERS, STATUS, SYNC_MS, Opener

YAML = (
    secplus_yaml("secplusv2", ENCODER_YAML)
    + """  - {platform: ratgdo, type: manually_operated, id: by_hand, name: By hand}
  - {platform: template, id: opened_by_hand, name: Opened by hand}
cover:
  - platform: ratgdo
    name: Door
    on_opening:
      - binary_sensor.template.publish:
          id: opened_by_hand
          state: !lambda return id(by_hand).state;
"""
)


@pytest.fixture
def opener(firmware: ctypes.CDLL) -> Opener:
    """The door is closed, and the encoder knows both ends from a move each way."""
    opener = Opener(firmware, ANSWERS).wait(SYNC_MS)
    opener.send(STATUS, OPENING).steps(WHOLE_MOVE, up=True).send(STATUS, OPEN).wait(
        5000
    )
    opener.send(STATUS, CLOSING).steps(WHOLE_MOVE, up=False)
    return opener.send(STATUS, CLOSED).wait(5000)


def test_a_door_moved_by_hand_shows_until_the_opener_moves_it(opener: Opener) -> None:
    opener.steps([STEP_MS] * 10, up=True).wait(200)
    assert opener.shown("By hand") == 1
    opener.send(STATUS, OPENING)
    assert opener.shown("By hand") == 0


def test_an_automation_on_the_door_reads_whether_it_moves_by_hand(
    opener: Opener,
) -> None:
    assert opener.shown("Opened by hand") == 0
    opener.steps([STEP_MS] * 10, up=True).wait(200)
    assert opener.shown("Opened by hand") == 1
