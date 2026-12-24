#pragma once
// In place of the component's file, whose drivers need an ESP32 or ESP8266: the tests put the bytes from
// the opener in and take out what ratgdo sends. Nothing takes time on the line.

#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

namespace esphome::ratgdo {

enum RatgdoUARTConfig {
  RATGDO_UART_8N1,
  RATGDO_UART_8E1,
};

class RatgdoUART {
 public:
  void begin(int baud, RatgdoUARTConfig config, int rx_pin, int tx_pin, bool invert) {}
  void write(const uint8_t *data, size_t len) { sent.insert(sent.end(), data, data + len); }
  void write(uint8_t data) { sent.push_back(data); }
  int available() { return static_cast<int>(received.size()); }
  int read() {
    if (this->available() == 0) {
      return -1;  // as the ESP32's driver
    }
    const uint8_t data = received.front();
    received.pop_front();
    return data;
  }
  void transmit_secplus2_preamble() {}
  void on_shutdown() {}

  static inline std::deque<uint8_t> received;
  static inline std::vector<uint8_t> sent;
};

}  // namespace esphome::ratgdo
