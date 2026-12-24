// The pins, in place of the host platform's gpio.cpp, whose pins have no level: the firmware's outputs keep
// theirs, and a test sets the inputs', which runs the interrupt as an edge does.
#include "esphome/components/host/gpio.h"
#include "esphome/core/hal.h"

#include <array>
#include <cstdint>
#include <cstdio>

static std::array<bool, 256> levels;
static std::array<const esphome::host::HostGPIOPin *, 256> with_interrupt;

namespace esphome {
namespace host {

bool HostGPIOPin::digital_read() { return levels[this->pin_] != this->inverted_; }
void HostGPIOPin::digital_write(bool value) { levels[this->pin_] = value != this->inverted_; }
void HostGPIOPin::pin_mode(gpio::Flags flags) {}
size_t HostGPIOPin::dump_summary(char *buffer, size_t len) const { return snprintf(buffer, len, "GPIO%u", this->pin_); }
ISRInternalGPIOPin HostGPIOPin::to_isr() const { return ISRInternalGPIOPin((void *) this); }
void HostGPIOPin::attach_interrupt_(void (*func)(void *), void *arg, gpio::InterruptType type) const {
  this->isr_func_ = func;
  this->isr_arg_ = arg;
  with_interrupt[this->pin_] = this;
}
void HostGPIOPin::detach_interrupt() const { this->isr_func_ = nullptr; }

}  // namespace host

bool ISRInternalGPIOPin::digital_read() { return static_cast<host::HostGPIOPin *>(this->arg_)->digital_read(); }

}  // namespace esphome

extern "C" {

bool fw_pin(uint8_t pin) { return levels[pin]; }
void fw_set_pin(uint8_t pin, bool level) {
  if (levels[pin] == level) {
    return;
  }
  levels[pin] = level;
  if (with_interrupt[pin] != nullptr) {
    with_interrupt[pin]->trigger_interrupt();
  }
}
}
