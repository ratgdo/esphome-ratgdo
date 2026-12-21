#pragma once

// Definitions for Secplus2Receive (secplus2_receive.h). secplus2.cpp defines
// RATGDO_SECPLUS2_RECEIVE_IMPL and includes this once; the guard keeps it out of the main.cpp
// ESPHome generates, which includes every header in the component. The including file supplies TAG
// and millis().
// Host supplies uart_ (available() and read()), rx_packet_, rx_byte_count_, rx_msg_start_,
// rx_last_read_, flags_.rx_reading_msg, print_packet() and decode_packet().

#ifdef RATGDO_SECPLUS2_RECEIVE_IMPL

#include "secplus2_receive.h"

namespace esphome::ratgdo::secplus2 {

template <typename Host>
void Secplus2Receive<Host>::start_rx_packet_()
{
    this->host_()->rx_packet_[0] = 0x55;
    this->host_()->rx_packet_[1] = 0x01;
    this->host_()->rx_packet_[2] = 0x00;
    this->host_()->rx_byte_count_ = 3;
}

template <typename Host>
optional<Command> Secplus2Receive<Host>::read_command()
{
    if (!this->host_()->flags_.rx_reading_msg) {
        while (this->host_()->uart_.available()) {
            uint8_t ser_byte = this->host_()->uart_.read();
            this->host_()->rx_last_read_ = millis();

            if (ser_byte != 0x55 && ser_byte != 0x01 && ser_byte != 0x00) {
                {
                    char hex[format_hex_pretty_size(1)];
                    ESP_LOG1(TAG, "Ignoring byte (%d): %s", this->host_()->rx_byte_count_, format_hex_pretty_to(hex, &ser_byte, 1));
                }
                this->host_()->rx_byte_count_ = 0;
                this->host_()->rx_msg_start_ = 0; // the bytes of a sync sequence come one after another
                continue;
            }
            this->host_()->rx_msg_start_ = ((this->host_()->rx_msg_start_ << 8) | ser_byte) & 0xffffff;
            this->host_()->rx_byte_count_++;

            // if we are at the start of a message, capture the next 16 bytes
            if (this->host_()->rx_msg_start_ == 0x550100) {
                this->start_rx_packet_();
                this->host_()->flags_.rx_reading_msg = true;
                break;
            }
        }
    }
    if (this->host_()->flags_.rx_reading_msg) {
        while (this->host_()->uart_.available()) {
            uint8_t ser_byte = this->host_()->uart_.read();
            this->host_()->rx_last_read_ = millis();
            this->host_()->rx_packet_[this->host_()->rx_byte_count_] = ser_byte;
            this->host_()->rx_byte_count_++;

            this->host_()->rx_msg_start_ = ((this->host_()->rx_msg_start_ << 8) | ser_byte) & 0xffffff;
            if (this->host_()->rx_msg_start_ == 0x550100) {
                ESP_LOGD(TAG, "Sync sequence found mid-packet. Discarding %d bytes and restarting.", this->host_()->rx_byte_count_ - 3);
                this->start_rx_packet_();
                continue;
            }

            // ESP_LOG1(TAG, "Received byte (%d): %02X", this->host_()->rx_byte_count_, ser_byte);

            if (this->host_()->rx_byte_count_ == PACKET_LENGTH) {
                this->host_()->flags_.rx_reading_msg = false;
                this->host_()->rx_byte_count_ = 0;
                this->host_()->rx_msg_start_ = 0;
                this->host_()->print_packet(LOG_STR("Received packet"), this->host_()->rx_packet_);
                return this->host_()->decode_packet(this->host_()->rx_packet_);
            }
        }

        if (millis() - this->host_()->rx_last_read_ > 100) {
            // if we have a partial packet and it's been over 100ms since last byte was read,
            // the rest is not coming (a full packet should be received in ~20ms),
            // discard it so we can read the following packet correctly
            ESP_LOGW(TAG, "Discard incomplete packet, length: %d", this->host_()->rx_byte_count_);
            this->host_()->flags_.rx_reading_msg = false;
            this->host_()->rx_byte_count_ = 0;
            this->host_()->rx_msg_start_ = 0;
        }
    }

    return { };
}

} // namespace esphome::ratgdo::secplus2

#endif // RATGDO_SECPLUS2_RECEIVE_IMPL
