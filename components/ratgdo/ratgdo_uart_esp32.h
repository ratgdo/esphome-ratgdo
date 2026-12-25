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

// Only on_shutdown() may be called before begin(), which restarts the chip when it fails
class RatgdoUART {
 public:
  void begin(InternalGPIOPin *rx_pin, InternalGPIOPin *tx_pin) {
    this->rx_pin_ = static_cast<gpio_num_t>(rx_pin->get_pin());
    this->tx_pin_ = static_cast<gpio_num_t>(tx_pin->get_pin());
    this->start_();
  }
  void write(const uint8_t *data, size_t len);
  void write(uint8_t data);
  int available();
  int read();

#ifdef PROTOCOL_SECPLUSV2
  // Sends the SecPlus 2.0 preamble using RMT
  void transmit_secplus2_preamble();
#endif

  void on_shutdown();

  static void uart_rx_isr_callback(uart_port_t uart_num, uart_select_notif_t uart_select_notif, BaseType_t *task_woken);

 private:
  // begin() without arguments: ESP_ERROR_CHECK keeps the signature as text in flash
  void start_();
  // The UART drives the TX pin
  void connect_tx_();

#ifdef PROTOCOL_SECPLUSV2
  // Security+ 2.0 preamble channel
  rmt_channel_handle_t rmt_chan_handle_{nullptr};
  rmt_encoder_handle_t rmt_copy_encoder_{nullptr};
  int rmt_channel_id_{0};
#endif

  gpio_num_t tx_pin_{GPIO_NUM_NC};  // until begin()
  gpio_num_t rx_pin_{GPIO_NUM_NC};
  bool rx_high_{false};  // RX buffer 3/4 full, warned
};

}  // namespace esphome::ratgdo

#endif
