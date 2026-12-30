"""The simulated Security+ 2.0 opener's door, compiled for the host: an Open soon after a Close."""

from pathlib import Path
import subprocess

import pytest

from tests.host_build import compile_cxx, require_compiler

HERE = Path(__file__).resolve().parent
OPENER = (
    HERE.parents[1] / ".agents/skills/hardware-test/templates/components/fake_secplus2"
)
# What the opener needs from ESPHome, ESP-IDF and the secplus library. The line is idle and every packet goes out
STUB = """
#pragma once
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
uint32_t millis();
void log_line(const char *format, ...);
#define ESP_LOGI(tag, ...) log_line(__VA_ARGS__)
#define ESP_LOGW ESP_LOGI
#define ESP_LOGE ESP_LOGI
#define ESP_ERROR_CHECK(x) (void) (x)
#define IRAM_ATTR
#define portMUX_TYPE int
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) (void) (x)
#define portEXIT_CRITICAL(x) (void) (x)
#define portENTER_CRITICAL_ISR(x) (void) (x)
#define portEXIT_CRITICAL_ISR(x) (void) (x)
#define pdTRUE 1
#define pdMS_TO_TICKS(x) (x)
#define ESP_OK 0
#define SIG_GPIO_OUT_IDX 0
#define U1TXD_OUT_IDX 0
using esp_err_t = int;
using gpio_num_t = int;
using QueueHandle_t = void *;
enum uart_port_t { UART_NUM_1 };
enum { UART_DATA_8_BITS, UART_PARITY_DISABLE, UART_STOP_BITS_1, UART_HW_FLOWCTRL_DISABLE, UART_SCLK_DEFAULT };
enum { UART_SIGNAL_TXD_INV = 1, UART_SIGNAL_RXD_INV = 2, UART_PIN_NO_CHANGE = -1, GPIO_INTR_ANYEDGE = 3 };
enum { UART_FIFO_OVF, UART_BUFFER_FULL };
struct uart_config_t { int baud_rate, data_bits, parity, stop_bits, flow_ctrl, source_clk; };
struct uart_event_t { int type; };
template<typename... T> int stub(T...) { return 0; }
#define uart_driver_install stub
#define uart_param_config stub
#define uart_set_rx_full_threshold stub
#define uart_set_line_inverse stub
#define uart_set_pin stub
#define uart_tx_chars stub
#define uart_wait_tx_done stub
#define uart_read_bytes stub
#define uart_write_bytes(port, data, size) ((int) (size))
#define xQueueReceive stub
#define gpio_pulldown_en stub
#define gpio_set_intr_type stub
#define gpio_install_isr_service stub
#define gpio_isr_handler_add stub
#define gpio_get_level stub
#define gpio_set_level stub
#define esp_rom_gpio_connect_out_signal stub
#define ets_delay_us stub
#define encode_wireline stub
#define decode_wireline stub
inline int64_t esp_timer_get_time() { return (int64_t) millis() * 1000; }
inline const char *esp_err_to_name(int) { return ""; }
namespace esphome {
namespace setup_priority { inline constexpr float HARDWARE = 800; }
inline uint32_t fnv1_hash(const char *) { return 0; }
struct ESPPreferenceObject {
  template<typename T> bool load(T *) { return false; }
  template<typename T> bool save(T *) { return true; }
};
struct Preferences {
  template<typename T> ESPPreferenceObject make_preference(uint32_t, bool) { return {}; }
  bool sync() { return true; }
};
inline Preferences preferences;
inline Preferences *global_preferences = &preferences;
struct Component {
  virtual void setup() {}
  virtual void loop() {}
  virtual float get_setup_priority() const { return 0; }
  void set_timeout(const char *, uint32_t, std::function<void()>) {}
};
}  // namespace esphome
"""
HEADERS = """driver/gpio.h driver/uart.h esp_rom_gpio.h esp_timer.h rom/ets_sys.h soc/gpio_sig_map.h secplus.h
esphome/core/component.h esphome/core/hal.h esphome/core/log.h esphome/core/preferences.h freertos/FreeRTOS.h
freertos/queue.h"""


@pytest.fixture(scope="module")
def door(tmp_path_factory):
    """Runs presses from an OPEN door; gives what the opener reported and the door's last position."""
    require_compiler()
    work = tmp_path_factory.mktemp("opener")
    (work / "stub.h").write_text(STUB)
    for header in HEADERS.split():
        (work / header).parent.mkdir(parents=True, exist_ok=True)
        (work / header).write_text('#include "stub.h"\n')
    sources = [HERE / "fake_secplus2_door.cpp", OPENER / "fake_secplus2.cpp"]
    compile_cxx(
        [
            "-w",
            f"-I{work}",
            f"-I{OPENER}",
            *map(str, sources),
            "-o",
            str(work / "door"),
        ],
        work,
        "the simulated opener",
    )

    def run(*arguments: str) -> tuple[list[str], float]:
        out = subprocess.run(
            [work / "door", *arguments], capture_output=True, text=True, check=True
        )
        *states, position = out.stdout.splitlines()
        return states, float(position.split()[1])

    return run


@pytest.mark.parametrize("gap", [0.1, 0.9])
def test_an_open_before_the_close_moved_the_door_is_obeyed(door, gap):
    states, position = door("1:0", f"{1 + gap}:1", "20")
    opening = 1 + gap + 1.8
    assert states == [f"{opening:.1f} OPENING", f"{opening + 1.7:.1f} STOPPED"]
    assert position == 1


def test_an_open_of_a_closing_door_turns_it(door):
    states, _ = door("1:0", "3:1", "20")
    # It goes down from 2.0 to 4.8 s, and needs as long to come back
    assert states == ["2.0 CLOSING", "4.8 OPENING", "7.6 OPEN"]


def test_a_second_open_does_not_start_it_again(door):
    states, _ = door("1:0", "1.3:1", "1.8:1", "20")
    assert states == ["3.1 OPENING", "4.8 STOPPED"]


def test_a_second_press_does_not_restart_the_wait(door):
    states, _ = door("1:0", "3:1", "3.5:1", "20")
    assert states == ["2.0 CLOSING", "4.8 OPENING", "7.6 OPEN"]
    assert door("1:0", "1.5:0", "5")[0] == ["2.0 CLOSING"]


def test_a_stop_ends_an_open_that_followed_a_close(door):
    states, _ = door("1:0", "1.3:1", "1.6:3", "20")
    assert states == ["2.6 STOPPED"]


def test_an_open_at_the_top_is_still_ignored(door):
    assert door("1:1", "10") == ([], 1)


def test_a_full_close_and_open(door):
    states, _ = door("1:0", "20:1", "40")
    assert states == ["2.0 CLOSING", "14.0 CLOSED", "21.0 OPENING", "33.0 OPEN"]
