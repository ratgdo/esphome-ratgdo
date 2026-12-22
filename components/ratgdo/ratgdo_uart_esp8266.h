#pragma once

#include "esphome/core/defines.h"

// esphome.h includes every header; dry contact builds have no uart: block
#if defined(USE_ESP8266) && !defined(PROTOCOL_DRYCONTACT)

#include "esphome/components/uart/uart.h"
#include "esphome/core/gpio.h"
#include "esphome/core/hal.h"

namespace esphome::ratgdo {

// Security+ 2.0 preamble timing (microseconds)
static constexpr uint16_t PREAMBLE_DURATION_US = 1300;
static constexpr uint16_t PREAMBLE_MARK_US = 130;

// ESPHome's software UART from the board yaml's uart: block, which sets the baud rate, parity, inversion and auto
// baud, and wakes the main loop on received bytes.
class RatgdoUART : public uart::UARTDevice {
public:
    void begin(uart::UARTComponent* uart, InternalGPIOPin* rx_pin, InternalGPIOPin* tx_pin)
    {
        this->set_uart_parent(uart);
        this->rx_pin_ = rx_pin;
        this->tx_pin_ = tx_pin;
    }

    using uart::UARTDevice::write;
    void write(const uint8_t* data, size_t len) { this->write_array(data, len); }

    void on_shutdown()
    {
        // Hold TX low through the restart: a released pin can float high, which holds the opener's
        // line low and shuts off the wall control
        this->tx_pin_->digital_write(this->tx_pin_->is_inverted()); // low on the pin either way
        this->tx_pin_->pin_mode(gpio::FLAG_OUTPUT);
        this->rx_pin_->pin_mode(gpio::FLAG_INPUT);
    }

    void transmit_secplus2_preamble()
    {
        this->parent_->set_tx_break(true);
        delayMicroseconds(PREAMBLE_DURATION_US);
        this->parent_->set_tx_break(false);
        delayMicroseconds(PREAMBLE_MARK_US);
    }

private:
    InternalGPIOPin* rx_pin_ { nullptr };
    InternalGPIOPin* tx_pin_ { nullptr };
};

} // namespace esphome::ratgdo

#endif
