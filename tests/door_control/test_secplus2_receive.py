"""Security+ 2.0 packet reader (Secplus2Receive): 19 byte packets found by the sync sequence
55 01 00 they start with. What the packet says is decoded elsewhere."""

from __future__ import annotations

import pytest

from .door import Door

SYNC = (0x55, 0x01, 0x00)
# How long a partial packet waits for its next byte
INCOMPLETE_MS = 100


def _packet(first: int) -> tuple[int, ...]:
    """A packet with 16 bytes counting up from first after the sync sequence."""
    return (*SYNC, *range(first, first + 16))


def _hex(packet: tuple[int, ...]) -> str:
    return ".".join(f"{byte:02X}" for byte in packet)


A = _packet(0x10)
B = _packet(0x80)


def test_complete_packet(sp2: Door) -> None:
    assert sp2.uart(*A).read() == _hex(A)
    assert sp2.read() is None


def test_nothing_received_reads_nothing(sp2: Door) -> None:
    assert sp2.read() is None


@pytest.mark.parametrize(
    "junk",
    [(0xFF,), (0x12, 0x34, 0x56), (0x00,), (0x55,), (0x55, 0x01), (0x01, 0x00)],
    ids=["ff", "three", "00", "55", "55-01", "01-00"],
)
def test_junk_before_the_sync_sequence_is_skipped(
    sp2: Door, junk: tuple[int, ...]
) -> None:
    assert sp2.uart(*junk, *A).read() == _hex(A)


def test_junk_alone_reads_nothing(sp2: Door) -> None:
    assert sp2.uart(0xFF, 0x12).read() is None
    assert sp2.unread == 0
    assert sp2.log_texts("Ignoring") == [
        "1 Ignoring byte (0): FF",
        "1 Ignoring byte (0): 12",
    ]


def test_sync_sequence_in_the_middle_of_a_packet_restarts_it(sp2: Door) -> None:
    assert sp2.uart(*A[:10], *B).read() == _hex(B)
    assert sp2.log_texts("Sync sequence") == [
        "D Sync sequence found mid-packet. Discarding 10 bytes and restarting."
    ]
    assert sp2.read() is None


def test_sync_sequence_split_between_calls_restarts_the_packet(sp2: Door) -> None:
    assert sp2.uart(*A[:10], *B[:2]).read() is None
    assert sp2.uart(*B[2:]).read() == _hex(B)


def test_packet_over_several_calls(sp2: Door) -> None:
    assert sp2.uart(*A[:2]).read() is None
    assert sp2.wait(10).uart(*A[2:3]).read() is None
    assert sp2.wait(10).uart(*A[3:18]).read() is None
    assert sp2.wait(10).uart(A[18]).read() == _hex(A)


def test_two_packets_are_read_one_per_call(sp2: Door) -> None:
    sp2.uart(*A, *B)
    assert sp2.read() == _hex(A)
    assert sp2.unread == len(B)
    assert sp2.read() == _hex(B)
    assert sp2.read() is None


def test_partial_packet_is_dropped_and_the_next_one_read(sp2: Door) -> None:
    assert sp2.uart(*A[:10]).read() is None
    assert sp2.wait(INCOMPLETE_MS + 1).read() is None
    assert sp2.log_texts("Discard") == ["W Discard incomplete packet, length: 10"]
    assert sp2.uart(*B).read() == _hex(B)
    assert not sp2.logs("Sync sequence"), sp2.trace()


def test_rest_of_a_dropped_packet_is_not_a_packet(sp2: Door) -> None:
    sp2.uart(*A[:10]).read()
    sp2.wait(INCOMPLETE_MS + 1).read()
    assert sp2.uart(*A[10:]).read() is None
    assert sp2.uart(*B).read() == _hex(B)


def test_partial_packet_is_kept_for_100_ms(sp2: Door) -> None:
    assert sp2.uart(*A[:10]).read() is None
    assert sp2.wait(INCOMPLETE_MS).read() is None
    assert not sp2.logs("Discard"), sp2.trace()
    assert sp2.uart(*A[10:]).read() == _hex(A)


def test_each_byte_starts_the_wait_again(sp2: Door) -> None:
    sp2.uart(*A[:10]).read()
    sp2.wait(80).uart(A[10]).read()
    assert sp2.wait(80).read() is None
    assert sp2.uart(*A[11:]).read() == _hex(A)


def test_partial_packet_waits_across_the_clock_rollover(sp2: Door) -> None:
    sp2.set_now(2**32 - 50)
    assert sp2.uart(*A[:10]).read() is None
    assert sp2.wait(INCOMPLETE_MS).read() is None
    assert sp2.uart(*A[10:]).read() == _hex(A)


def test_junk_inside_the_sync_sequence_breaks_it(sp2: Door) -> None:
    """55 01 FF 00 is not the start of a packet."""
    assert sp2.uart(0x55, 0x01, 0xFF, 0x00, *A[3:]).read() is None


@pytest.mark.parametrize(
    "noise",
    [(0x55, 0x01, 0xFF, 0x00), (0x55, 0xFF, 0x01, 0x00), (0x55, 0x01, 0xFF)],
    ids=["55-01-ff-00", "55-ff-01-00", "55-01-ff"],
)
def test_packet_right_after_a_broken_sync_sequence_is_read(
    sp2: Door, noise: tuple[int, ...]
) -> None:
    """The packet starts at its own 55, with nothing dropped to get there."""
    assert sp2.uart(*noise, *A).read() == _hex(A)
    assert not sp2.logs("Sync sequence"), sp2.trace()
    assert sp2.read() is None


def test_bytes_left_from_the_last_packet_do_not_start_one(sp2: Door) -> None:
    """The last packet ends in 55 01; noise and a 00 after it are not a sync sequence."""
    packet = (*A[:17], 0x55, 0x01)
    assert sp2.uart(*packet).read() == _hex(packet)
    assert sp2.uart(0xFF, 0x00, *B[3:]).read() is None
    assert sp2.uart(*B).read() == _hex(B)


def test_zero_right_after_a_packet_ending_in_55_01_does_not_start_one(
    sp2: Door,
) -> None:
    packet = (*A[:17], 0x55, 0x01)
    assert sp2.uart(*packet).read() == _hex(packet)
    assert sp2.uart(0x00, *B[3:]).read() is None
    assert sp2.uart(*B).read() == _hex(B)
    assert not sp2.logs("Sync sequence"), sp2.trace()


def test_zero_after_a_dropped_packet_ending_in_55_01_does_not_start_one(
    sp2: Door,
) -> None:
    assert sp2.uart(*A[:8], 0x55, 0x01).read() is None
    assert sp2.wait(INCOMPLETE_MS + 1).read() is None
    assert sp2.log_texts("Discard") == ["W Discard incomplete packet, length: 10"]
    assert sp2.uart(0x00, *B[3:]).read() is None
    assert sp2.uart(*B).read() == _hex(B)
    assert not sp2.logs("Sync sequence"), sp2.trace()
