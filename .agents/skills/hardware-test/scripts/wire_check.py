"""Check the wires between two boards in both directions, or blink a board's LED to find it. Nothing is flashed.

  wire_check.py wires PORT_A MAC_A PORT_B MAC_B A:B...    pins by GPIO number: 5:21 is A's GPIO5 to B's GPIO21
  wire_check.py blink PORT MAC [--seconds S]

For an ESP8266 and a classic ESP32 (GPIO 0 to 27), bare test boards with nothing else on the pins: each pin named is
driven high and low. The boards are held in the ROM loader, so no firmware runs, and restart at the end. Run it before
a pair's first use and as soon as one fault shows on one pair only: a wire that is off in one direction looks like a
firmware that hears nothing.

Exit 0 when every wire follows its own pin and no other, 1 when one does not, 2 when a board is not the one named, the
check did not finish or a board was not reset.
The interpreter needs esptool.
"""

import argparse
import sys
import time

from compare_code import fail

SETTLE = 0.02  # s from a level to the read
ROUNDS = 3  # an open pin can read right once
LED = 2


class Esp8266:
    SET, CLEAR, ON, OFF, READ = (0x60000300 + n for n in (4, 8, 0x10, 0x14, 0x18))
    PADS = {0: 0x34, 2: 0x38, 4: 0x3C, 5: 0x40, 12: 4, 13: 8, 14: 0xC, 15: 0x10}

    def pad(self, pin: int, up: bool) -> list[tuple[int, ...]]:
        """The register writes that make the pin a GPIO, with a pull-up when asked. It has no pull-down."""
        return [(0x60000800 + self.PADS[pin], (0x30 if pin >= 12 else 0) | up << 7)]


class Esp32:
    SET, CLEAR, ON, OFF, READ = (0x3FF44000 + n for n in (8, 0xC, 0x24, 0x28, 0x3C))
    # fmt: off
    PADS = {
        0: 0x44, 2: 0x40, 4: 0x48, 5: 0x6C, 12: 0x34, 13: 0x38, 14: 0x30, 15: 0x3C, 16: 0x4C, 17: 0x50,
        18: 0x70, 19: 0x74, 21: 0x7C, 22: 0x80, 23: 0x8C, 25: 0x24, 26: 0x28, 27: 0x2C,
    }
    # The pull of these comes from the RTC pads' registers, not from the ones above
    RTC = {
        0: 0x98, 2: 0x9C, 4: 0x94, 12: 0xA8, 13: 0xA4, 14: 0xAC, 15: 0xA0, 25: 0x84, 26: 0x88, 27: 0xB0,
    }
    # fmt: on

    def pad(self, pin: int, up: bool) -> list[tuple[int, ...]]:
        """The same, an input too, with a pull to the level that the wire is not driven to."""
        writes = [(0x3FF49000 + self.PADS[pin], 0x2A00 | (0x100 if up else 0x80))]
        if pin in self.RTC:
            writes.append(
                (0x3FF48400 + self.RTC[pin], 1 << (27 if up else 28), 3 << 27)
            )
        return writes


CHIPS = {"ESP8266": Esp8266, "ESP32": Esp32}


class Board:
    def __init__(self, port: str, mac: str) -> None:
        import esptool.cmds

        self.port = port
        self.loader = esptool.cmds.detect_chip(port)
        try:
            found = ":".join(f"{byte:02x}" for byte in self.loader.read_mac())
        except (OSError, RuntimeError):
            reset([self])
            raise
        name = self.loader.CHIP_NAME
        if found != mac.lower() or name not in CHIPS:
            reset([self])
            fail(
                f"{port} is an {name} with {found}, not an ESP8266 or ESP32 with {mac}"
            )
        self.regs = CHIPS[name]()

    def write(self, register: int, pin: int) -> None:
        self.loader.write_reg(register, 1 << pin)

    def listen(self, pin: int, up: bool = True) -> None:
        self.write(self.regs.OFF, pin)
        self.pad(pin, up)

    def pad(self, pin: int, up: bool) -> None:
        for write in self.regs.pad(pin, up):
            self.loader.write_reg(*write)

    def drive(self, pin: int, high: bool) -> None:
        if isinstance(self.regs, Esp32):
            self.loader.write_reg(0x3FF44530 + 4 * pin, 0x100)  # from the GPIO register
        self.pad(pin, high)
        self.write(self.regs.SET if high else self.regs.CLEAR, pin)
        self.write(self.regs.ON, pin)

    def levels(self) -> int:
        """The level of every pin, a bit each."""
        return self.loader.read_reg(self.regs.READ)


def followers(source: Board, pin: int, target: Board, pins: list[int]) -> list[int]:
    """The target's pins that read each level that the source's pin is driven to."""
    left = set(pins)
    for high in (True, False) * ROUNDS:
        for other in pins:
            target.listen(other, up=not high)
        source.drive(pin, high)
        time.sleep(SETTLE)
        levels = target.levels()
        left &= {other for other in pins if levels >> other & 1 == high}
    source.listen(pin)
    return sorted(left)


def check(a: Board, b: Board, wires: list[tuple[int, int]]) -> int:
    """How many directions of these wires are wrong."""
    ends = [list(pins) for pins in zip(*wires, strict=True)]
    for board, pins in zip((a, b), ends, strict=True):
        for pin in pins:
            board.listen(pin)
    bad = 0
    for pin_a, pin_b in wires:
        for name, source, pin, target, pins, want in (
            ("A to B", a, pin_a, b, ends[1], pin_b),
            ("B to A", b, pin_b, a, ends[0], pin_a),
        ):
            found = followers(source, pin, target, pins)
            ok = found == [want]
            bad += not ok
            print(
                f"{name}: GPIO{pin} drives {found or 'nothing'}, {'ok' if ok else f'BAD, should be [{want}]'}"
            )
    return bad


def reset(boards: list[Board]) -> bool:
    """Restart every board, also when one of them no longer answers. Did all of them restart?"""
    done = True
    for board in boards:
        try:
            board.loader.hard_reset()
        except (OSError, RuntimeError) as error:
            done = False
            print(
                f"{board.port} was not reset, power it off and on: {error}",
                file=sys.stderr,
            )
    return done


def wire(text: str) -> tuple[int, int]:
    a, b = text.split(":")
    return int(a), int(b)


def blink(args: argparse.Namespace) -> int:
    board = Board(args.port, args.mac)
    try:
        for i in range(max(2, int(args.seconds * 4))):
            board.drive(LED, bool(i % 2))
            time.sleep(0.25)
    finally:
        done = reset([board])
    return 0 if done else 2


def wires(args: argparse.Namespace) -> int:
    boards = [Board(args.port_a, args.mac_a)]
    try:
        boards.append(Board(args.port_b, args.mac_b))
        for board, pins in zip(boards, zip(*args.wires, strict=True), strict=True):
            if unknown := set(pins) - board.regs.PADS.keys():
                fail(f"no pin {sorted(unknown)} on this {board.loader.CHIP_NAME}")
        bad = check(*boards, args.wires)
    finally:
        done = reset(boards)
    if not done:
        return 2
    print(f"{bad} BAD" if bad else "WIRES OK")
    return 1 if bad else 0


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    sub = parser.add_subparsers(dest="command", required=True)
    w = sub.add_parser("wires")
    for name in ("port_a", "mac_a", "port_b", "mac_b"):
        w.add_argument(name)
    w.add_argument("wires", nargs="+", type=wire, metavar="A:B")
    b = sub.add_parser("blink")
    b.add_argument("port")
    b.add_argument("mac")
    b.add_argument("--seconds", type=float, default=30)
    args = parser.parse_args()
    try:
        sys.exit(blink(args) if args.command == "blink" else wires(args))
    except (OSError, RuntimeError) as error:  # what pyserial and esptool raise
        fail(f"the check did not finish: {error}")


if __name__ == "__main__":
    main()
