#pragma once
#include <driver/gpio.h>
#include <esp_rom_sys.h>

// Test-only quadrature writer for fake_encoder_esp32.yaml (ESP-IDF). Pin numbers are the encoder pins of
// the ESP32 D1 mini builds (wemos_d1_mini32). Same waveform as fake_encoder.h.
static constexpr gpio_num_t FAKE_ENC_A = GPIO_NUM_18; // D5
static constexpr gpio_num_t FAKE_ENC_B = GPIO_NUM_19; // D6

// Full quadrature cycles, each starting and ending at 11 (A high, B high). The pins stay inputs while
// they drive, so the encoder interrupt sees every edge, and go back to plain inputs after.
inline void fake_encoder_burst(bool down, int cycles)
{
    static const uint8_t DOWN[4] = { 0b10, 0b00, 0b01, 0b11 };
    static const uint8_t UP[4] = { 0b01, 0b00, 0b10, 0b11 };
    const uint8_t* seq = down ? DOWN : UP;
    gpio_set_level(FAKE_ENC_A, 1);
    gpio_set_level(FAKE_ENC_B, 1);
    gpio_set_direction(FAKE_ENC_A, GPIO_MODE_INPUT_OUTPUT);
    gpio_set_direction(FAKE_ENC_B, GPIO_MODE_INPUT_OUTPUT);
    for (int i = 0; i < cycles; i++) {
        for (int k = 0; k < 4; k++) {
            gpio_set_level(FAKE_ENC_A, seq[k] >> 1);
            gpio_set_level(FAKE_ENC_B, seq[k] & 1);
            esp_rom_delay_us(400);
        }
    }
    gpio_set_direction(FAKE_ENC_A, GPIO_MODE_INPUT);
    gpio_set_direction(FAKE_ENC_B, GPIO_MODE_INPUT);
}

// The soft stop at the end of a full travel: single steps after these gaps, as a real opener slows near
// its limit.
static constexpr int FAKE_ENC_SOFT_STEPS = 6;
static constexpr uint32_t FAKE_ENC_SOFT_GAPS_MS[FAKE_ENC_SOFT_STEPS] = { 300, 500, 800, 1300, 2000, 2600 };

// One full quadrature cycle.
inline void fake_encoder_step(bool down) { fake_encoder_burst(down, 1); }
