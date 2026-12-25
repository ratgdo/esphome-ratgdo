#pragma once

#include "esphome/core/defines.h"

#include <cstdint>

namespace esphome::ratgdo {

// Security+ 2.0 preamble, for both drivers below: the line held low, then released, before each packet
static constexpr uint16_t PREAMBLE_DURATION_US = 1300;
static constexpr uint16_t PREAMBLE_MARK_US = 130;

}  // namespace esphome::ratgdo

#ifdef USE_ESP32
#include "ratgdo_uart_esp32.h"
#elif defined(USE_ESP8266)
#include "ratgdo_uart_esp8266.h"
#endif
