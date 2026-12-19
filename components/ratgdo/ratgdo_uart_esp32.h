#pragma once

#include "esphome/core/defines.h"

#ifdef USE_ESP32

#ifdef PROTOCOL_SECPLUSV2
#include <driver/rmt_tx.h>
#endif
#include <driver/uart.h>
#include <driver/uart_select.h>
#include <freertos/FreeRTOS.h>
#include <stddef.h>
#include <stdint.h>

namespace esphome::ratgdo {

enum RatgdoUARTConfig {
    RATGDO_UART_8N1,
    RATGDO_UART_8E1,
};

class RatgdoUART {
public:
    RatgdoUART();
    ~RatgdoUART();

    void begin(int baud, RatgdoUARTConfig config, int rx_pin, int tx_pin,
        bool invert);
    void write(const uint8_t* data, size_t len);
    void write(uint8_t data);
    // Inline: with no RX interrupt since the buffer was last found empty, no driver call
    int available() { return this->rx_notified_ ? this->buffered_() : 0; }
    int read();
    // Asks the driver on the next read even with no RX interrupt, in case one was missed
    void recheck_rx() { this->rx_notified_ = true; }

#ifdef PROTOCOL_SECPLUSV2
    // Sends the SecPlus 2.0 preamble using RMT
    void transmit_secplus2_preamble();
#endif

    void on_shutdown();

    static void uart_rx_isr_callback(uart_port_t uart_num,
        uart_select_notif_t uart_select_notif, BaseType_t* task_woken);

private:
    int buffered_();
    // The IDF select callback gets the port but no context argument: it finds the instance here
    static RatgdoUART* instances_[UART_NUM_MAX];
#ifdef PROTOCOL_SECPLUSV2
    // Security+ 2.0 preamble channel
    rmt_channel_handle_t rmt_chan_handle_ { nullptr };
    rmt_encoder_handle_t rmt_copy_encoder_ { nullptr };
    int rmt_channel_id_ { 0 };
#endif

    // 4-byte members
    int tx_pin_ { -1 };
    int rx_pin_ { -1 };
    int uart_num_ { -1 };

    // 1-byte members packed at the end
    bool inverted_ { true };
    bool is_initialized_ { false };
    bool rx_high_ { false }; // RX buffer 3/4 full, warned
    volatile bool rx_notified_ { true }; // set by the RX ISR, cleared by available()
};

} // namespace esphome::ratgdo

#endif
