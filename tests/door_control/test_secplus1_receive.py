"""Security+ 1.0 packet reader (Secplus1Receive): the bytes on the bus, put together into packets.

A command byte is 0x30 to 0x3A. 0x38, 0x39 and 0x3A are queries, followed by the opener's response;
the reader waits for a second byte after 0x36 too. The rest come alone and are stored with 0 as the
second byte.
"""

from __future__ import annotations

import pytest

from .door import Door

# How long a query waits for its response
INCOMPLETE_MS = 100


@pytest.mark.parametrize("byte", [0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x37])
def test_one_byte_packet(sp1: Door, byte: int) -> None:
    assert sp1.uart(byte).read() == f"{byte:02X}.00"


@pytest.mark.parametrize("query", [0x36, 0x38, 0x39, 0x3A])
def test_two_byte_packet(sp1: Door, query: int) -> None:
    assert sp1.uart(query, 0x05).read() == f"{query:02X}.05"


def test_response_in_a_later_call(sp1: Door) -> None:
    assert sp1.uart(0x38).read() is None
    assert sp1.wait(10).uart(0x02).read() == "38.02"


def test_nothing_received_reads_nothing(sp1: Door) -> None:
    assert sp1.read() is None


@pytest.mark.parametrize("junk", [0x00, 0x2F, 0x3B, 0xFF])
def test_junk_before_a_packet_is_ignored(sp1: Door, junk: int) -> None:
    assert sp1.uart(junk, junk, 0x38, 0x02).read() == "38.02"
    assert sp1.log_texts("Ignoring byte") == [f"1 Ignoring byte [{junk:02X}]"] * 2


def test_junk_alone_reads_nothing(sp1: Door) -> None:
    assert sp1.uart(0x00, 0xFF).read() is None
    assert sp1.unread == 0


def test_one_byte_packet_does_not_keep_the_second_byte_of_the_last(sp1: Door) -> None:
    assert sp1.uart(0x38, 0x02).read() == "38.02"
    assert sp1.uart(0x30).read() == "30.00"


def test_two_packets_are_read_one_per_call(sp1: Door) -> None:
    sp1.uart(0x38, 0x02, 0x39, 0x04)
    assert sp1.read() == "38.02"
    assert sp1.unread == 2
    assert sp1.read() == "39.04"
    assert sp1.read() is None


def test_two_one_byte_packets_are_read_one_per_call(sp1: Door) -> None:
    sp1.uart(0x30, 0x31)
    assert sp1.read() == "30.00"
    assert sp1.read() == "31.00"
    assert sp1.read() is None


def test_junk_after_a_packet_is_not_a_packet(sp1: Door) -> None:
    sp1.uart(0x38, 0x02, 0xFF, 0xFF)
    assert sp1.read() == "38.02"
    assert sp1.read() is None


@pytest.mark.parametrize("byte", [0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x37])
def test_a_command_byte_is_never_a_response(sp1: Door, byte: int) -> None:
    """0x32 would read as a door that stopped, and 0x31 is what a wall panel sends as it starts."""
    assert sp1.uart(0x38, byte).read() == f"{byte:02X}.00"


def test_query_in_place_of_a_response_starts_its_own_packet(sp1: Door) -> None:
    assert sp1.uart(0x38, 0x39, 0x04).read() == "39.04"
    assert sp1.logs("Discard incomplete packet: [38 ...]"), sp1.trace()


def test_one_byte_command_in_place_of_a_response_is_a_packet(sp1: Door) -> None:
    assert sp1.uart(0x38, 0x30).read() == "30.00"
    assert sp1.logs("Discard incomplete packet: [38 ...]"), sp1.trace()
    # Read as a whole: the next byte is not its response
    assert sp1.uart(0x3A, 0x01).read() == "3A.01"


def test_query_with_no_response_is_dropped(sp1: Door) -> None:
    assert sp1.uart(0x38).read() is None
    assert sp1.wait(INCOMPLETE_MS + 1).read() is None
    assert sp1.log_texts("Discard") == ["W Discard incomplete packet: [38 ...]"]
    assert sp1.uart(0x39, 0x04).read() == "39.04"


def test_a_quiet_bus_after_a_packet_drops_nothing(sp1: Door) -> None:
    assert sp1.uart(0x38, 0x02).read() == "38.02"
    assert sp1.wait(INCOMPLETE_MS + 1).read() is None
    assert not sp1.logs("Discard"), sp1.trace()


def test_late_response_is_not_joined_to_a_dropped_query(sp1: Door) -> None:
    sp1.uart(0x38).read()
    sp1.wait(INCOMPLETE_MS + 1).read()
    assert sp1.uart(0x02).read() is None
    assert sp1.logs("Ignoring byte [02]"), sp1.trace()


def test_query_is_kept_for_100_ms(sp1: Door) -> None:
    assert sp1.uart(0x38).read() is None
    assert sp1.wait(INCOMPLETE_MS).read() is None
    assert not sp1.logs("Discard"), sp1.trace()
    assert sp1.uart(0x02).read() == "38.02"


def test_query_waits_across_the_clock_rollover(sp1: Door) -> None:
    sp1.set_now(2**32 - 50)
    assert sp1.uart(0x38).read() is None
    assert sp1.wait(INCOMPLETE_MS).read() is None
    assert sp1.uart(0x02).read() == "38.02"


def test_echo_of_a_sent_byte_is_dropped(sp1_echo: Door) -> None:
    sp1_echo.expect_echo(0x30).uart(0x30, 0x31)
    assert sp1_echo.read() == "31.00"
    assert sp1_echo.read() is None


def test_echo_is_dropped_once(sp1_echo: Door) -> None:
    """The same byte again is the wall panel's own."""
    assert sp1_echo.expect_echo(0x30).uart(0x30, 0x30).read() == "30.00"
    assert sp1_echo.read() is None


def test_bytes_waiting_when_ratgdo_sends_are_read_before_the_echo(
    sp1_echo: Door,
) -> None:
    sp1_echo.uart(0x30, 0x32).expect_echo(0x30).uart(0x30, 0x31)
    assert sp1_echo.read() == "30.00"
    assert sp1_echo.read() == "32.00"
    assert sp1_echo.read() == "31.00"
    assert sp1_echo.read() is None


def test_more_bytes_waiting_than_the_echo_count_holds_are_all_read(
    sp1_echo: Door,
) -> None:
    """The count stops at 255: the first byte is not taken for the echo, though it reads the same."""
    sp1_echo.uart(0x30, *[0x31] * 255).expect_echo(0x30)
    packets = [sp1_echo.read() for _ in range(256)]
    assert packets == ["30.00", *["31.00"] * 255]
    assert sp1_echo.unread == 0


def test_another_byte_where_the_echo_was_due_is_kept(sp1_echo: Door) -> None:
    """A collision: the byte read is not the one sent. It is a packet, and nothing more is
    dropped after it."""
    sp1_echo.expect_echo(0x30).uart(0x31, 0x30)
    assert sp1_echo.read() == "31.00"
    assert sp1_echo.read() == "30.00"


def test_echo_between_a_query_and_its_response_is_dropped(sp1_echo: Door) -> None:
    assert sp1_echo.uart(0x38).read() is None
    assert sp1_echo.expect_echo(0x30).uart(0x30, 0x02).read() == "38.02"


def test_an_echo_restarts_the_wait_for_a_response(sp1_echo: Door) -> None:
    """It was on the bus too, so the bus was not quiet."""
    assert sp1_echo.uart(0x38).read() is None
    sp1_echo.wait(60).expect_echo(0x30).uart(0x30)
    assert sp1_echo.read() is None
    assert sp1_echo.wait(60).read() is None
    assert sp1_echo.uart(0x02).read() == "38.02"


@pytest.mark.parametrize("query", [0x38, 0x39, 0x3A])
def test_echo_of_a_query_is_read(sp1_echo: Door, query: int) -> None:
    """It starts the packet its response completes."""
    sp1_echo.expect_echo(query).uart(query, 0x02)
    assert sp1_echo.read() == f"{query:02X}.02"
    assert sp1_echo.read() is None


def test_nothing_sent_drops_nothing(sp1_echo: Door) -> None:
    assert sp1_echo.uart(0x38, 0x00).read() == "38.00"
