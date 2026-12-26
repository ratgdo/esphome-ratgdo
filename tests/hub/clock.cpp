// The clock and the sleep of ESPHome's host platform, in place of its hal.cpp and wake_host.cpp: time
// passes only when the firmware waits, so the tests run at once. ESPHome still starts intervals at a
// random offset, so no test may depend on when one falls.
#include "esphome/core/hal.h"
#include "esphome/core/wake.h"
#include "ratgdo_uart.h"

#include <algorithm>
#include <atomic>
#include <cstdint>

static uint64_t now_us = 0;

namespace esphome {

uint32_t millis() { return static_cast<uint32_t>(now_us / 1000); }
uint64_t millis_64() { return now_us / 1000; }
uint64_t micros_64() { return now_us; }
uint32_t micros() { return static_cast<uint32_t>(now_us); }
void delay(uint32_t ms) { now_us += ms * 1000ULL; }
void delayMicroseconds(uint32_t us) { now_us += us; }
void arch_restart() {}
uint32_t arch_get_cpu_cycle_count() { return static_cast<uint32_t>(now_us); }

std::atomic<uint8_t> g_wake_requested{0};

namespace internal {
int g_wake_socket_fd = -1;
fd_set g_read_fds{};
// At least 1 ms, so that a loop that never waits still moves the clock. The next byte from the opener ends it
void wakeable_delay(uint32_t ms) {
  const uint64_t until = now_us + std::max<uint32_t>(ms, 1) * 1000ULL;
  const uint64_t arrival = ratgdo::RatgdoUART::next_arrival_us();
  if (arrival < until) {
    wake_request_set();
  }
  now_us = std::min(until, arrival);
}
}  // namespace internal

bool wake_register_fd(int fd) { return true; }
void wake_unregister_fd(int fd) {}
void wake_setup() {}
void wake_scheduler_threadsafe() {}
void wake_loop_threadsafe() { wake_request_set(); }

}  // namespace esphome
