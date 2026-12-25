#include "encoder_input.h"

#include "esphome/core/helpers.h"

namespace esphome::ratgdo {

void EncoderInput::setup(InternalGPIOPin *pin_a, InternalGPIOPin *pin_b) {
  pin_a->setup();
  pin_b->setup();
  this->isr_pin_a_ = pin_a->to_isr();
  this->isr_pin_b_ = pin_b->to_isr();
  pin_a->attach_interrupt(EncoderInput::isr, this, gpio::INTERRUPT_ANY_EDGE);
  pin_b->attach_interrupt(EncoderInput::isr, this, gpio::INTERRUPT_ANY_EDGE);
  // Initialise prev_state_ from the actual pin levels so the first ISR fire
  // gets a valid transition rather than always-from-00.
  bool pa = pin_a->digital_read();
  bool pb = pin_b->digital_read();
  {
    InterruptLock lock;
    this->prev_state_ = (static_cast<uint8_t>(pa) << 1) | static_cast<uint8_t>(pb);
    this->delta_ = 0;
  }
}

int16_t EncoderInput::take_steps() {
  const uint32_t now = millis();
  if (now - this->last_drain_ms_ < DRAIN_MS) {
    return 0;
  }
  this->last_drain_ms_ = now;
  InterruptLock lock;
  const int16_t steps = this->delta_;
  this->delta_ = 0;
  return steps;
}

void IRAM_ATTR HOT EncoderInput::isr(EncoderInput *arg) {
  // Quadrature encoder lookup table
  // Index = (prev_state << 2) | curr_state, where state = (a << 1) | b
  // Maps every state transition to +1 (CW) or -1 (CCW)
  // Invalid transitions (skip-2 states from excessive bounce) map to 0
  // clang-format off: one row per previous state
  static constexpr int8_t ENC_TABLE[16] = {
     0, -1, +1,  0,  // prev=00 → {00,01,10,11}
    +1,  0,  0, -1,  // prev=01 → {00,01,10,11}
    -1,  0,  0, +1,  // prev=10 → {00,01,10,11}
     0, +1, -1,  0,  // prev=11 → {00,01,10,11}
  };
  // clang-format on
  // Two bits a step in one word: the ESP8266 would keep the table in RAM
  static constexpr uint32_t STEPS = [] {
    uint32_t word = 0;
    for (int i = 0; i < 16; i++) {
      word |= (static_cast<uint32_t>(ENC_TABLE[i]) & 3) << (2 * i);
    }
    return word;
  }();
  bool a = arg->isr_pin_a_.digital_read();
  bool b = arg->isr_pin_b_.digital_read();
  uint8_t curr = (static_cast<uint8_t>(a) << 1) | static_cast<uint8_t>(b);
  // The two bits moved to the top and back down keep their sign
  const int8_t step = static_cast<int32_t>(STEPS << (30 - 2 * ((arg->prev_state_ << 2) | curr))) >> 30;
  arg->prev_state_ = curr;

  if (step == 0)
    return;  // invalid/skip-2 transition; update prev_state but don't count

  // Net running sum: accumulate signed steps and emit when the dominant
  // direction has built up COUNTS_PER_STEP net counts. This tolerates an occasional
  // wrong-direction transition from noise.
  arg->cycle_count_ = arg->cycle_count_ + step;
  if (arg->cycle_count_ >= COUNTS_PER_STEP) {
    arg->delta_ = arg->delta_ + 1;
    arg->cycle_count_ = 0;
  } else if (arg->cycle_count_ <= -COUNTS_PER_STEP) {
    arg->delta_ = arg->delta_ - 1;
    arg->cycle_count_ = 0;
  }
}

}  // namespace esphome::ratgdo
