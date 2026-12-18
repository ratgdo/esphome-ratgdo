#pragma once
#include <Arduino.h>

// Test-only quadrature writer for fake_encoder.yaml. Pin numbers are the D1 mini encoder pins.
static constexpr uint8_t FAKE_ENC_A = 14; // D5
static constexpr uint8_t FAKE_ENC_B = 12; // D6

// Full quadrature cycles, each starting and ending at 11 (A high, B high). The pins drive only for
// the cycles and go back to inputs with pull-ups, which also idle at 11, so the waveform is the same
// as switching per cycle.
inline void fake_encoder_burst(bool down, int cycles)
{
    static const uint8_t DOWN[4] = { 0b10, 0b00, 0b01, 0b11 };
    static const uint8_t UP[4] = { 0b01, 0b00, 0b10, 0b11 };
    const uint8_t* seq = down ? DOWN : UP;
    pinMode(FAKE_ENC_A, OUTPUT);
    pinMode(FAKE_ENC_B, OUTPUT);
    for (int i = 0; i < cycles; i++) {
        for (int k = 0; k < 4; k++) {
            digitalWrite(FAKE_ENC_A, seq[k] >> 1);
            digitalWrite(FAKE_ENC_B, seq[k] & 1);
            delayMicroseconds(400);
        }
    }
    pinMode(FAKE_ENC_A, INPUT_PULLUP);
    pinMode(FAKE_ENC_B, INPUT_PULLUP);
}

// The soft stop at the end of a full travel: single steps after these gaps, as a real opener slows near
// its limit.
static constexpr int FAKE_ENC_SOFT_STEPS = 6;
static constexpr uint32_t FAKE_ENC_SOFT_GAPS_MS[FAKE_ENC_SOFT_STEPS] = { 300, 500, 800, 1300, 2000, 2600 };

// One full quadrature cycle.
inline void fake_encoder_step(bool down) { fake_encoder_burst(down, 1); }
