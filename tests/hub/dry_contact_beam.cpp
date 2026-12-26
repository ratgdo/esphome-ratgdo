#include "firmware.h"

extern "C" {

// Time passes without loop()
void pass_us(uint32_t us) { esphome::delayMicroseconds(us); }
void run_loop() { loop(); }
}
