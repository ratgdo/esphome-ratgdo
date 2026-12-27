#pragma once

#include "esphome/core/defines.h"

#ifdef USE_ESP32

#ifdef PROTOCOL_SECPLUSV2
#include <driver/rmt_tx.h>
#endif
#include <driver/gpio.h>
#include <driver/uart.h>
#include <driver/uart_select.h>
#include <freertos/FreeRTOS.h>
#include <stddef.h>
#include <stdint.h>

#include "esphome/core/gpio.h"

namespace esphome::ratgdo {

// Nothing may be called before begin(), which restarts the chip when it fails
class RatgdoUART {
 public:
  void begin(InternalGPIOPin *rx_pin, InternalGPIOPin *tx_pin) {
    this->tx_pin_ = static_cast<gpio_num_t>(tx_pin->get_pin());
    this->start_(rx_pin->get_pin());
  }
  // Security+ 2.0's packet: returns while it still goes out, about 20 ms
  void write(const uint8_t *data, size_t len);
  // Security+ 1.0's byte: returns once it is out, as the gap to the next one is counted from there
  void write(uint8_t data);
  int available();
  int read();

#ifdef PROTOCOL_SECPLUSV2
  // Sends the SecPlus 2.0 preamble using RMT
  void transmit_secplus2_preamble();
#endif

  void on_shutdown(InternalGPIOPin *rx_pin, InternalGPIOPin *tx_pin);

  static void uart_rx_isr_callback(uart_port_t uart_num, uart_select_notif_t uart_select_notif, BaseType_t *task_woken);

 private:
  // Apart from begin(): ESP_ERROR_CHECK keeps the signature as text in flash, so it is a short one
  void start_(int rx_pin);
  // The UART drives the TX pin
  void connect_tx_();

#ifdef PROTOCOL_SECPLUSV2
  // Security+ 2.0 preamble channel
  rmt_channel_handle_t rmt_chan_handle_{nullptr};
  rmt_encoder_handle_t rmt_copy_encoder_{nullptr};
  int rmt_channel_id_{0};
#endif

  gpio_num_t tx_pin_;    // set by begin(); the number itself, for the switch between RMT and UART
  bool rx_high_{false};  // RX buffer 3/4 full, warned
};

}  // namespace esphome::ratgdo

#endif
