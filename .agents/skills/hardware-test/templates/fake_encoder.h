#pragma once
#include <Arduino.h>

// Test-only quadrature writer for fake_encoder.yaml. Pin numbers are the D1 mini encoder pins.
static constexpr uint8_t FAKE_ENC_A = 14; // D5
static constexpr uint8_t FAKE_ENC_B = 12; // D6

static void fake_encoder_write_(const uint8_t* seq)
{
    pinMode(FAKE_ENC_A, OUTPUT);
    pinMode(FAKE_ENC_B, OUTPUT);
    for (int k = 0; k < 4; k++) {
        digitalWrite(FAKE_ENC_A, seq[k] >> 1);
        digitalWrite(FAKE_ENC_B, seq[k] & 1);
        delayMicroseconds(400);
    }
    pinMode(FAKE_ENC_A, INPUT_PULLUP);
    pinMode(FAKE_ENC_B, INPUT_PULLUP);
}

// One full quadrature cycle, starting and ending at 11 (A high, B high).
inline void fake_encoder_step(bool down)
{
    static const uint8_t DOWN[4] = { 0b10, 0b00, 0b01, 0b11 };
    static const uint8_t UP[4] = { 0b01, 0b00, 0b10, 0b11 };
    fake_encoder_write_(down ? DOWN : UP);
}

inline void fake_encoder_burst(bool down, int cycles)
{
    for (int i = 0; i < cycles; i++)
        fake_encoder_step(down);
}
