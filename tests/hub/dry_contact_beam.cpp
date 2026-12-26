#include "firmware.h"

extern "C" {

// Time passes without loop()
void pass_us(uint32_t us) { esphome::delayMicroseconds(us); }
// Without the wait for the next pass, in which the sensor would miss its pulses
void run_loop() {
  esphome::App.set_loop_interval(0);
  loop();
}
}
