#pragma once
// In place of the component's file, whose drivers need an ESP32 or ESP8266: the tests put the bytes from
// the opener in and take out what ratgdo sends. A byte from the opener arrives once the time it takes at
// the baud rate is over, and wakes the main loop, as the ESP32's driver does.

#include "esphome/core/defines.h"
#include "esphome/core/gpio.h"
#include "esphome/core/hal.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <iterator>
#include <vector>

namespace esphome {
uint64_t micros_64();  // clock.cpp
}  // namespace esphome

namespace esphome::ratgdo {

class RatgdoUART {
 public:
  struct Byte {
    uint64_t arrives_us;
    uint8_t data;
  };

  void begin(InternalGPIOPin *rx_pin, InternalGPIOPin *tx_pin) {
    this->rx_pin_ = rx_pin;
    this->tx_pin_ = tx_pin;
  }
  void write(const uint8_t *data, size_t len) { sent.insert(sent.end(), data, data + len); }
  void write(uint8_t data) { sent.push_back(data); }
  int available() { return std::distance(received.begin(), next_on_the_line()); }
  int read() {
    if (this->available() == 0) {
      return -1;  // as the ESP32's driver
    }
    const uint8_t data = received.front().data;
    received.pop_front();
    return data;
  }
  void transmit_secplus2_preamble() {}
  // Only with the pins it began with
  void on_shutdown(InternalGPIOPin *rx_pin, InternalGPIOPin *tx_pin) {
    released = rx_pin == this->rx_pin_ && tx_pin == this->tx_pin_;
  }

  // Puts a byte on the line, behind those still on it
  static void receive(uint8_t data) {
    line_free_us = std::max(line_free_us, micros_64()) + BYTE_US;
    received.push_back({line_free_us, data});
  }

  // When the next byte still on the line is here
  static uint64_t next_arrival_us() {
    const auto next = next_on_the_line();
    return next == received.end() ? UINT64_MAX : next->arrives_us;
  }
  static std::deque<Byte>::iterator next_on_the_line() {
    return std::find_if(received.begin(), received.end(),
                        [now = micros_64()](const Byte &byte) { return byte.arrives_us > now; });
  }

#ifdef RATGDO_UART_BAUD_RATE
  static constexpr uint32_t BYTE_US = (10 + RATGDO_UART_PARITY_BITS) * 1000000 / RATGDO_UART_BAUD_RATE;
#else
  static constexpr uint32_t BYTE_US = 0;  // dry contact has no line, but clock.cpp asks it for the next byte
#endif
  static inline uint64_t line_free_us;
  static inline std::deque<Byte> received;
  static inline std::vector<uint8_t> sent;
  static inline bool released = false;  // the driver holds the line released through a restart

 private:
  InternalGPIOPin *rx_pin_{nullptr};
  InternalGPIOPin *tx_pin_{nullptr};
};

}  // namespace esphome::ratgdo
