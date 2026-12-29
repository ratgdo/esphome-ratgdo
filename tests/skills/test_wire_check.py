"""Tests for the hardware-test skill's wire_check.py, on two simulated chips and the wires between them."""

import sys
from types import SimpleNamespace

import pytest
import wire_check  # the path comes from conftest.py

MACS = {"d1": "24:6f:28:00:00:01", "esp": "24:6f:28:00:00:02"}


class Chip:
    """The GPIO registers of one chip. wires: (this chip's pin, the other chip, its pin), as this end hears them."""

    def __init__(self, port: str, name: str) -> None:
        self.CHIP_NAME, self.port = name, port
        self.regs = wire_check.CHIPS[name]()
        self.on = self.level = 0
        self.pulls: dict[int, int] = {}
        self.wires: list[tuple[int, Chip, int]] = []
        self.stuck = 0  # pins that read high whatever drives them
        self.resets = 0
        self.blinks = 0

    def read_mac(self):
        return bytes.fromhex(MACS[self.port].replace(":", ""))

    def write_reg(self, register: int, value: int, mask: int = 0xFFFFFFFF) -> None:
        r = self.regs
        if register == r.SET:
            self.level |= value
            self.blinks += 1
        elif register == r.CLEAR:
            self.level &= ~value
        elif register == r.ON:
            self.on |= value
        elif register == r.OFF:
            self.on &= ~value
        else:
            self.pulls[register] = self.pulls.get(register, 0) & ~mask | value

    def pulled(self, pin: int) -> bool | None:
        """The level of the pin's own pull, None without one."""
        if self.CHIP_NAME == "ESP8266":
            register, up, down = 0x60000800 + self.regs.PADS[pin], 0x80, 0
        elif pin in self.regs.RTC:
            register, up, down = 0x3FF48400 + self.regs.RTC[pin], 1 << 27, 1 << 28
        else:
            register, up, down = 0x3FF49000 + self.regs.PADS[pin], 0x100, 0x80
        value = self.pulls.get(register, 0)
        return True if value & up else False if value & down else None

    def read_reg(self, register: int) -> int:
        assert register == self.regs.READ
        value = self.stuck
        for pin in self.regs.PADS:
            high = self.pulled(pin)
            if high is None:  # an open pin without a pull picks up its neighbours
                high = any(chip.on & chip.level for _, chip, _ in self.wires)
            for own, other, far in self.wires:
                if own == pin and other.on >> far & 1:
                    high = bool(other.level >> far & 1)
            value |= high << pin
        return value

    def hard_reset(self) -> None:
        self.resets += 1


@pytest.fixture
def pair(monkeypatch):
    """Runs main() on a D1 mini whose GPIO5 and 4 go to an ESP32's GPIO21 and 22."""
    d1, esp = Chip("d1", "ESP8266"), Chip("esp", "ESP32")
    d1.wires = [(5, esp, 21), (4, esp, 22)]
    esp.wires = [(21, d1, 5), (22, d1, 4)]
    cmds = SimpleNamespace(detect_chip={"d1": d1, "esp": esp}.get)
    monkeypatch.setitem(sys.modules, "esptool", SimpleNamespace(cmds=cmds))
    monkeypatch.setitem(sys.modules, "esptool.cmds", cmds)
    monkeypatch.setattr(wire_check, "time", SimpleNamespace(sleep=lambda s: None))

    def run(*arguments: str) -> int:
        monkeypatch.setattr("sys.argv", ["wire_check.py", *arguments])
        try:
            wire_check.main()
        except SystemExit as stop:
            return stop.code
        return 0

    boards = ("d1", MACS["d1"], "esp", MACS["esp"])
    run.wires = lambda *wires: run("wires", *boards, *wires)
    run.d1, run.esp = d1, esp
    return run


def test_good_wires(pair, capsys):
    assert pair.wires("5:21", "4:22") == 0
    assert capsys.readouterr().out.endswith("WIRES OK\n")
    assert (pair.d1.resets, pair.esp.resets) == (1, 1)
    assert pair.d1.on == pair.esp.on == 0


def test_a_wire_that_works_one_way_only(pair, capsys):
    pair.esp.wires.pop(0)  # the ESP32 no longer hears the D1 mini's TX
    assert pair.wires("5:21", "4:22") == 1
    out = capsys.readouterr().out
    assert "A to B: GPIO5 drives nothing, BAD, should be [21]" in out
    assert "B to A: GPIO21 drives [5], ok" in out
    assert out.endswith("1 BAD\n")


def test_an_open_pin_that_picks_up_its_neighbour(pair, capsys):
    pair.d1.wires.pop(0)  # the D1 mini no longer hears the ESP32's TX
    assert pair.wires("5:21", "4:22") == 1
    assert "B to A: GPIO21 drives nothing, BAD" in capsys.readouterr().out


@pytest.mark.parametrize("pin", [23, *sorted(wire_check.Esp32.RTC)])
def test_an_open_pin_of_the_esp32(pair, capsys, pin):
    assert pair.wires("5:21", f"4:{pin}") == 1
    assert "A to B: GPIO4 drives nothing, BAD" in capsys.readouterr().out


def test_a_pin_that_is_always_high_does_not_follow(pair, capsys):
    pair.esp.stuck = 1 << 21
    assert pair.wires("5:21", "4:22") == 1
    assert "A to B: GPIO5 drives nothing, BAD" in capsys.readouterr().out


def test_crossed_and_shorted_wires(pair, capsys):
    assert pair.wires("5:22", "4:21") == 1
    assert "A to B: GPIO5 drives [21], BAD, should be [22]" in capsys.readouterr().out
    pair.esp.wires.append((22, pair.d1, 5))
    assert pair.wires("5:21", "4:22") == 1
    assert "A to B: GPIO5 drives [21, 22], BAD" in capsys.readouterr().out


def test_another_board_is_not_driven(pair, capsys):
    pair.esp.CHIP_NAME = "ESP32-S3"
    assert pair.wires("5:21") == 2
    pair.esp.CHIP_NAME = "ESP32"
    assert pair("blink", "esp", MACS["d1"]) == 2
    assert pair.d1.on == pair.esp.on == 0
    assert (pair.d1.resets, pair.esp.resets) == (1, 2)


def test_blink(pair):
    assert pair("blink", "esp", MACS["esp"].upper(), "--seconds", "2") == 0
    assert pair.esp.blinks == 4
    assert pair.esp.resets == 1


def test_a_stopped_blink_resets_the_board(pair, monkeypatch):
    def stop(seconds):
        raise KeyboardInterrupt

    monkeypatch.setattr(wire_check, "time", SimpleNamespace(sleep=stop))
    with pytest.raises(KeyboardInterrupt):
        pair("blink", "esp", MACS["esp"])
    assert pair.esp.resets == 1


def test_a_lost_board_is_no_wiring_fault(pair, monkeypatch, capsys):
    def lost(*arguments):
        raise OSError("device disconnected")

    monkeypatch.setattr(pair.d1, "read_reg", lost)
    monkeypatch.setattr(pair.d1, "hard_reset", lost)
    assert pair.wires("5:21", "4:22") == 2
    error = capsys.readouterr().err
    assert "d1 was not reset" in error
    assert "did not finish: device disconnected" in error
    assert pair.esp.resets == 1


def test_a_board_that_does_not_restart_fails_the_check(pair, monkeypatch, capsys):
    def lost():
        raise OSError("gone")

    monkeypatch.setattr(pair.esp, "hard_reset", lost)
    assert pair.wires("5:21", "4:22") == 2
    out = capsys.readouterr()
    assert "esp was not reset" in out.err
    assert "WIRES OK" not in out.out


def test_a_board_that_does_not_give_its_mac_is_reset(pair, monkeypatch):
    def lost():
        raise RuntimeError("no answer")

    monkeypatch.setattr(pair.esp, "read_mac", lost)
    assert pair.wires("5:21", "4:22") == 2
    assert (pair.d1.resets, pair.esp.resets) == (1, 1)


def test_a_check_that_stops_halfway_is_no_wiring_fault(pair, monkeypatch, capsys):
    def lost(register):
        raise RuntimeError("no answer")

    monkeypatch.setattr(pair.esp, "read_reg", lost)
    assert pair.wires("5:21", "4:22") == 2
    assert "did not finish: no answer" in capsys.readouterr().err
    assert (pair.d1.resets, pair.esp.resets) == (1, 1)
