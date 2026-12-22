#pragma once

// Definitions for Secplus1Receive (secplus1_receive.h). secplus1.cpp defines
// RATGDO_SECPLUS1_RECEIVE_IMPL and includes this once; the guard keeps it out of the main.cpp
// ESPHome generates, which includes every header in the component. The including file supplies TAG
// and millis().
// Host supplies uart_ (available() and read()), rx_packet_, rx_byte_count_, last_rx_,
// flags_.rx_reading_msg, print_rx_packet() and decode_packet(), and on the ESP8266 echo_byte_ and
// echo_after_, which transmit_byte() sets.

#ifdef RATGDO_SECPLUS1_RECEIVE_IMPL

#include "secplus1_receive.h"

namespace esphome::ratgdo::secplus1 {

template <typename Host>
void Secplus1Receive<Host>::wait_for_packet_()
{
    this->host_()->flags_.rx_reading_msg = false;
    this->host_()->rx_byte_count_ = 0;
}

template <typename Host>
optional<RxCommand> Secplus1Receive<Host>::end_rx_packet_()
{
    this->wait_for_packet_();
    this->host_()->print_rx_packet(this->host_()->rx_packet_);
    return this->host_()->decode_packet(this->host_()->rx_packet_);
}

template <typename Host>
optional<RxCommand> Secplus1Receive<Host>::end_one_byte_packet_()
{
    this->host_()->rx_packet_[this->host_()->rx_byte_count_++] = 0;
    return this->end_rx_packet_();
}

template <typename Host>
optional<RxCommand> Secplus1Receive<Host>::read_command()
{
    if (!this->host_()->flags_.rx_reading_msg) {
        while (this->host_()->uart_.available()) {
            uint8_t ser_byte = this->host_()->uart_.read();
            this->host_()->last_rx_ = millis();
#ifdef USE_ESP8266
            if (this->is_echo_(ser_byte))
                continue;
#endif

            if (ser_byte < 0x30 || ser_byte > 0x3A) {
                char hex[format_hex_pretty_size(1)];
                ESP_LOG1(TAG, "Ignoring byte [%s]", format_hex_pretty_to(hex, &ser_byte, 1));
                this->wait_for_packet_();
                continue;
            }
            this->host_()->rx_packet_[this->host_()->rx_byte_count_++] = ser_byte;
            this->host_()->flags_.rx_reading_msg = true;

            if (is_one_byte_packet_(ser_byte)) {
                return this->end_one_byte_packet_();
            }

            break;
        }
    }
    if (this->host_()->flags_.rx_reading_msg) {
        while (this->host_()->uart_.available()) {
            uint8_t ser_byte = this->host_()->uart_.read();
            this->host_()->last_rx_ = millis();
#ifdef USE_ESP8266
            if (this->is_echo_(ser_byte))
                continue;
#endif

            if (ser_byte >= 0x30 && ser_byte <= 0x3A) {
                {
                    char hex[format_hex_pretty_size(1)];
                    ESP_LOG1(TAG, "Discard incomplete packet: [%s ...]", format_hex_pretty_to(hex, &this->host_()->rx_packet_[0], 1));
                }
                this->host_()->rx_packet_[0] = ser_byte;
                this->host_()->rx_byte_count_ = 1;
                if (is_one_byte_packet_(ser_byte)) {
                    return this->end_one_byte_packet_();
                }
                continue;
            }

            this->host_()->rx_packet_[this->host_()->rx_byte_count_++] = ser_byte;

            if (this->host_()->rx_byte_count_ == RX_LENGTH) {
                return this->end_rx_packet_();
            }
        }

        if (millis() - this->host_()->last_rx_ > 100) {
            // if we have a partial packet and it's been over 100ms since last byte was read,
            // the rest is not coming (a full packet should be received in ~20ms),
            // discard it so we can read the following packet correctly
            {
                char hex[format_hex_pretty_size(1)];
                ESP_LOGW(TAG, "Discard incomplete packet: [%s ...]", format_hex_pretty_to(hex, &this->host_()->rx_packet_[0], 1));
            }
            this->wait_for_packet_();
        }
    }

    return { };
}

#ifdef USE_ESP8266
template <typename Host>
bool Secplus1Receive<Host>::is_echo_(uint8_t ser_byte)
{
    // The write blocks until sent, so on this half-duplex line the echo is the first byte read after those already
    // waiting, however late the loop reads it. 0 marks no pending echo; a received 0x00 is a real reply.
    if (this->host_()->echo_byte_ == 0)
        return false;
    if (this->host_()->echo_after_ > 0) {
        this->host_()->echo_after_--;
        return false;
    }
    bool echo = ser_byte == this->host_()->echo_byte_;
    this->host_()->echo_byte_ = 0;
    return echo;
}
#endif

} // namespace esphome::ratgdo::secplus1

#endif // RATGDO_SECPLUS1_RECEIVE_IMPL
