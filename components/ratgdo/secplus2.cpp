
#ifdef PROTOCOL_SECPLUSV2

#include "secplus2.h"
#include "ratgdo.h"

#include "common.h"
#include "esphome/core/application.h"
#include "esphome/core/gpio.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "esphome/core/scheduler.h"

extern "C" {
#include "secplus.h"
}

namespace esphome::ratgdo {
namespace secplus2 {

    using namespace scheduler_ids;

    // MAX_CODES_WITHOUT_FLASH_WRITE is a bit of a guess
    // since we write the flash at most every every 1min
    //
    // We want the rolling counter to be high enough that the
    // GDO will accept the command after an unexpected reboot
    // that did not save the counter to flash in time which
    // results in the rolling counter being behind what the GDO
    // expects.
    static const uint8_t MAX_CODES_WITHOUT_FLASH_WRITE = 60;

    ESPHOME_LOG_TAG(TAG, "ratgdo_secplus2");

    void Secplus2::setup(RATGDOComponent* ratgdo, Scheduler* scheduler, InternalGPIOPin* rx_pin, InternalGPIOPin* tx_pin)
    {
        this->ratgdo_ = ratgdo;
        this->scheduler_ = scheduler;
        this->tx_pin_ = tx_pin;
        this->rx_pin_ = rx_pin;

#ifdef USE_ESP8266
        this->uart_.begin(ratgdo->get_uart(), rx_pin, tx_pin);
#else
        this->uart_.begin(9600, RATGDO_UART_8N1, rx_pin->get_pin(), tx_pin->get_pin(), true);
#endif

        this->traits_.set_features(Traits::all());
        this->last_status_ms_ = App.get_loop_component_start_time();
        this->start_status_watchdog();
    }

    void Secplus2::loop()
    {
        if (this->flags_.transmit_pending) {
            if (!this->transmit_packet()) {
                return;
            }
        }

        auto cmd = this->read_command();
        if (cmd) {
            this->handle_command(*cmd);
        }
    }

    void Secplus2::dump_config()
    {
        ESP_LOGCONFIG(TAG,
            "  Rolling Code Counter: %" PRIu32 "\n"
            "  Client ID: %" PRIu64 "\n"
            "  Protocol: SEC+ v2",
            *this->rolling_code_counter_, this->client_id_);
    }

    void Secplus2::on_shutdown()
    {
        this->uart_.on_shutdown();
    }

    void Secplus2::sync_helper()
    {
        bool synced = true;
        if (*this->ratgdo_->door_state == DoorState::UNKNOWN) {
            this->query_status();
            synced = false;
        }
        if (*this->ratgdo_->openings == 0) {
            this->query_openings();
            synced = false;
        }
        // Not every Security+ 2.0 opener has TTC, so a missing reply must not hold up the sync
        if (*this->ratgdo_->ttc_state == TtcState::TTC_UNKNOWN) {
            this->query_ttc_state();
        }
        if (*this->ratgdo_->ttc_limit == TTC_LIMIT_UNKNOWN) {
            this->query_ttc_limit();
        }
        if (*this->ratgdo_->ttc_countdown == TTC_COUNTDOWN_UNKNOWN) {
            this->query_ttc_countdown();
        }
        if (*this->ratgdo_->paired_total == PAIRED_DEVICES_UNKNOWN) {
            this->query_paired_devices(PairedDevice::ALL);
            synced = false;
        }
        if (*this->ratgdo_->paired_remotes == PAIRED_DEVICES_UNKNOWN) {
            this->query_paired_devices(PairedDevice::REMOTE);
            synced = false;
        }
        if (*this->ratgdo_->paired_keypads == PAIRED_DEVICES_UNKNOWN) {
            this->query_paired_devices(PairedDevice::KEYPAD);
            synced = false;
        }
        if (*this->ratgdo_->paired_wall_controls == PAIRED_DEVICES_UNKNOWN) {
            this->query_paired_devices(PairedDevice::WALL_CONTROL);
            synced = false;
        }
        if (*this->ratgdo_->paired_accessories == PAIRED_DEVICES_UNKNOWN) {
            this->query_paired_devices(PairedDevice::ACCESSORY);
            synced = false;
        }

        if (synced) {
            return;
        }

        if (this->sync_tries_ == 2) { // made a few attempts and no progress
            // increment rolling code counter by some amount in case we crashed without writing to flash the latest value
            this->increment_rolling_code_counter(MAX_CODES_WITHOUT_FLASH_WRITE);
        }

        // not sync-ed after 30s, notify failure
        if (millis() - this->sync_start_ > 30000) {
            ESP_LOGW(TAG, "Triggering sync failed actions.");
            this->ratgdo_->sync_failed = true;
        } else {
            if (this->sync_tries_ % 3 == 0) {
                this->sync_delay_ += this->sync_delay_ / 2;
            }
            this->sync_tries_++;
            // Capture only this so the callback stays within the scheduler's inline storage
            this->scheduler_->set_timeout(this->ratgdo_, TIMEOUT_SYNC, this->sync_delay_, [this]() { this->sync_helper(); });
        };
    }

    void Secplus2::sync()
    {
        this->scheduler_->cancel_timeout(this->ratgdo_, TIMEOUT_SYNC);
        this->sync_start_ = millis();
        this->sync_delay_ = 500;
        this->sync_tries_ = 0;
        this->sync_helper();
    }

    void Secplus2::start_status_watchdog()
    {
        this->ratgdo_->set_interval(INTERVAL_STATUS_WATCHDOG, STATUS_WATCHDOG_POLL, [this]() {
            // Rollover-safe: unsigned subtraction wraps correctly across millis() overflow.
            const uint32_t now = App.get_loop_component_start_time();
            if (static_cast<uint32_t>(now - this->last_status_ms_) > STATUS_WATCHDOG_TIMEOUT) {
                ESP_LOGW(TAG, "No status received in 6 minutes, querying status");
                this->query_status();
                this->last_status_ms_ = now;
            }
        });
    }

    void Secplus2::light_action(LightAction action)
    {
        if (action == LightAction::UNKNOWN) {
            return;
        }
        this->send_command(Command(CommandType::LIGHT, static_cast<uint8_t>(action)));
    }

    void Secplus2::lock_action(LockAction action)
    {
        if (action == LockAction::UNKNOWN) {
            return;
        }
        this->send_command(Command(CommandType::LOCK, static_cast<uint8_t>(action)));
    }

    Result Secplus2::call(Args args)
    {
        using Tag = Args::Tag;
        if (args.tag == Tag::query_status) {
            this->send_command(CommandType::GET_STATUS);
        } else if (args.tag == Tag::query_openings) {
            this->send_command(CommandType::GET_OPENINGS);
        } else if (args.tag == Tag::get_rolling_code_counter) {
            return Result(RollingCodeCounter { std::addressof(this->rolling_code_counter_) });
        } else if (args.tag == Tag::set_rolling_code_counter) {
            this->set_rolling_code_counter(args.value.set_rolling_code_counter.counter);
        } else if (args.tag == Tag::set_client_id) {
            this->set_client_id(args.value.set_client_id.client_id);
        } else if (args.tag == Tag::query_paired_devices) {
            this->query_paired_devices(args.value.query_paired_devices.kind);
        } else if (args.tag == Tag::query_paired_devices_all) {
            this->query_paired_devices();
        } else if (args.tag == Tag::clear_paired_devices) {
            this->clear_paired_devices(args.value.clear_paired_devices.kind);
        } else if (args.tag == Tag::activate_learn) {
            this->activate_learn();
        } else if (args.tag == Tag::inactivate_learn) {
            this->inactivate_learn();
        } else if (args.tag == Tag::ttc_action_tx) {
            this->send_ttc_action(TtcActionCode::TTC_TOGGLE);
        } else if (args.tag == Tag::query_ttc_state) {
            this->query_ttc_state();
        } else if (args.tag == Tag::query_ttc_limit) {
            this->query_ttc_limit();
        } else if (args.tag == Tag::set_ttc_limit) {
            this->set_ttc_limit(args.value.set_ttc_limit.seconds);
        } else if (args.tag == Tag::query_ttc_countdown) {
            this->query_ttc_countdown();
        }
        return { };
    }

    void Secplus2::query_status()
    {
        this->send_command(CommandType::GET_STATUS);
    }

    void Secplus2::query_openings()
    {
        this->send_command(CommandType::GET_OPENINGS);
    }

    // These five TTC_* commands are all sent with nibble=1, matching what
    // the wall control sends for the same commands.

    // Both byte1 values were determined empirically. The "HOLD" and "REL"
    // (release) buttons on an 880LM wall control were pressed repeatedly,
    // and the resulting messages were captured as log messages in ratgdo's
    // web console. The same message (byte1=4) was observed for both the HOLD
    // and REL-ease functions, so it's a toggle. byte1=5 was found by probing
    // other values and observing which one disabled TTC.
    void Secplus2::send_ttc_action(TtcActionCode action)
    {
        this->send_command(Command { CommandType::TTC_ACTION, 1, static_cast<uint8_t>(action), 0 });
    }

    void Secplus2::query_ttc_state()
    {
        this->send_command(Command { CommandType::TTC_GET_STATE, 1 });
    }

    void Secplus2::query_ttc_limit()
    {
        this->send_command(Command { CommandType::TTC_GET_LIMIT, 1 });
    }

    // seconds == 0 disables TTC entirely (TTC_SET_LIMIT{0} has never been
    // observed on the wire - TTC_ACTION(DISABLE) is the confirmed mechanism).
    // nibble=1: matches every observed TTC_SET_LIMIT sender.
    // Used from a local Web UI while reverse-engineering this protocol, but
    // omitted from this feature for safety.
    void Secplus2::set_ttc_limit(uint16_t seconds)
    {
        if (seconds == 0) {
            this->send_ttc_action(TtcActionCode::TTC_DISABLE);
        } else {
            this->send_command(Command { CommandType::TTC_SET_LIMIT, 1,
                static_cast<uint8_t>(seconds >> 8), static_cast<uint8_t>(seconds & 0xff) });
        }
    }

    void Secplus2::query_ttc_countdown()
    {
        this->send_command(Command { CommandType::TTC_GET_COUNTDOWN, 1 });
    }

    void Secplus2::query_paired_devices()
    {
        // A counted loop keeps an initializer list out of RAM on ESP8266
        static_assert(static_cast<uint8_t>(PairedDevice::ALL) == 0 && static_cast<uint8_t>(PairedDevice::REMOTE) == 1
                && static_cast<uint8_t>(PairedDevice::KEYPAD) == 2 && static_cast<uint8_t>(PairedDevice::WALL_CONTROL) == 3
                && static_cast<uint8_t>(PairedDevice::ACCESSORY) == 4,
            "the loop below queries ALL through ACCESSORY as 0 to 4");
        uint32_t timeout = 0;
        for (uint8_t i = static_cast<uint8_t>(PairedDevice::ALL); i <= static_cast<uint8_t>(PairedDevice::ACCESSORY); i++) {
            timeout += 200;
            auto kind = static_cast<PairedDevice>(i);
            this->ratgdo_->set_timeout(timeout, [this, kind] { this->query_paired_devices(kind); });
        }
    }

    void Secplus2::query_paired_devices(PairedDevice kind)
    {
        ESP_LOGD(TAG, "Query paired devices of type: %s", LOG_STR_ARG(PairedDevice_to_string(kind)));
        this->send_command(Command { CommandType::GET_PAIRED_DEVICES, static_cast<uint8_t>(kind) });
    }

    // wipe devices from memory based on get paired devices nibble values
    void Secplus2::clear_paired_devices(PairedDevice kind)
    {
        if (kind == PairedDevice::UNKNOWN) {
            return;
        }
        ESP_LOGW(TAG, "Clear paired devices of type: %s", LOG_STR_ARG(PairedDevice_to_string(kind)));
        if (kind == PairedDevice::ALL) {
            this->ratgdo_->set_timeout(200, [this] { this->send_command(Command { CommandType::CLEAR_PAIRED_DEVICES, static_cast<uint8_t>(PairedDevice::REMOTE) - 1 }); }); // wireless
            this->ratgdo_->set_timeout(400, [this] { this->send_command(Command { CommandType::CLEAR_PAIRED_DEVICES, static_cast<uint8_t>(PairedDevice::KEYPAD) - 1 }); }); // keypads
            this->ratgdo_->set_timeout(600, [this] { this->send_command(Command { CommandType::CLEAR_PAIRED_DEVICES, static_cast<uint8_t>(PairedDevice::WALL_CONTROL) - 1 }); }); // wall controls
            this->ratgdo_->set_timeout(800, [this] { this->send_command(Command { CommandType::CLEAR_PAIRED_DEVICES, static_cast<uint8_t>(PairedDevice::ACCESSORY) - 1 }); }); // accessories
            this->ratgdo_->set_timeout(1000, [this] { this->query_status(); });
            this->ratgdo_->set_timeout(1200, [this] { this->query_paired_devices(); });
        } else {
            uint8_t dev_kind = static_cast<uint8_t>(kind) - 1;
            this->send_command(Command { CommandType::CLEAR_PAIRED_DEVICES, dev_kind }); // just requested device
            this->ratgdo_->set_timeout(200, [this] { this->query_status(); });
            this->ratgdo_->set_timeout(400, [this, kind] { this->query_paired_devices(kind); });
        }
    }

    // Learn functions
    void Secplus2::activate_learn()
    {
        // Send LEARN with nibble = 0 then nibble = 1 to mimic wall control learn button
        this->send_command(Command { CommandType::LEARN, 0 });
        this->ratgdo_->set_timeout(150, [this] { this->send_command(Command { CommandType::LEARN, 1 }); });
        this->ratgdo_->set_timeout(500, [this] { this->query_status(); });
    }

    void Secplus2::inactivate_learn()
    {
        // Send LEARN twice with nibble = 0 to inactivate learn and get status to update switch state
        this->send_command(Command { CommandType::LEARN, 0 });
        this->ratgdo_->set_timeout(150, [this] { this->send_command(Command { CommandType::LEARN, 0 }); });
        this->ratgdo_->set_timeout(500, [this] { this->query_status(); });
    }

    optional<Command> Secplus2::read_command()
    {
        if (!this->flags_.rx_reading_msg) {
            while (this->uart_.available()) {
                uint8_t ser_byte = this->uart_.read();
                this->rx_last_read_ = millis();

                if (ser_byte != 0x55 && ser_byte != 0x01 && ser_byte != 0x00) {
                    {
                        char hex[format_hex_pretty_size(1)];
                        ESP_LOG1(TAG, "Ignoring byte (%d): %s", this->rx_byte_count_, format_hex_pretty_to(hex, &ser_byte, 1));
                    }
                    this->rx_byte_count_ = 0;
                    continue;
                }
                this->rx_msg_start_ = ((this->rx_msg_start_ << 8) | ser_byte) & 0xffffff;
                this->rx_byte_count_++;

                // if we are at the start of a message, capture the next 16 bytes
                if (this->rx_msg_start_ == 0x550100) {
                    this->rx_packet_[0] = 0x55;
                    this->rx_packet_[1] = 0x01;
                    this->rx_packet_[2] = 0x00;
                    this->rx_byte_count_ = 3;

                    this->flags_.rx_reading_msg = true;
                    break;
                }
            }
        }
        if (this->flags_.rx_reading_msg) {
            while (this->uart_.available()) {
                uint8_t ser_byte = this->uart_.read();
                this->rx_last_read_ = millis();
                this->rx_packet_[this->rx_byte_count_] = ser_byte;
                this->rx_byte_count_++;

                this->rx_msg_start_ = ((this->rx_msg_start_ << 8) | ser_byte) & 0xffffff;
                if (this->rx_msg_start_ == 0x550100) {
                    ESP_LOGD(TAG, "Sync sequence found mid-packet. Discarding %d bytes and restarting.", this->rx_byte_count_ - 3);
                    this->rx_packet_[0] = 0x55;
                    this->rx_packet_[1] = 0x01;
                    this->rx_packet_[2] = 0x00;
                    this->rx_byte_count_ = 3;
                    continue;
                }

                // ESP_LOG1(TAG, "Received byte (%d): %02X", this->rx_byte_count_, ser_byte);

                if (this->rx_byte_count_ == PACKET_LENGTH) {
                    this->flags_.rx_reading_msg = false;
                    this->rx_byte_count_ = 0;
                    this->print_packet(LOG_STR("Received packet"), this->rx_packet_);
                    return this->decode_packet(this->rx_packet_);
                }
            }

            if (millis() - this->rx_last_read_ > 100) {
                // if we have a partial packet and it's been over 100ms since last byte was read,
                // the rest is not coming (a full packet should be received in ~20ms),
                // discard it so we can read the following packet correctly
                ESP_LOGW(TAG, "Discard incomplete packet, length: %d", this->rx_byte_count_);
                this->flags_.rx_reading_msg = false;
                this->rx_byte_count_ = 0;
            }
        }

        return { };
    }

    void Secplus2::print_packet(const esphome::LogString* prefix, const WirePacket& packet) const
    {
        constexpr size_t hex_size = format_hex_pretty_size(PACKET_LENGTH);
        char hex_buf[hex_size];
        ESP_LOGD(TAG, "%s: [%s]", LOG_STR_ARG(prefix), format_hex_pretty_to(hex_buf, packet, PACKET_LENGTH));
    }

    // fixed's low 32 bits are the sender's client_id. It is helpful to know
    // what sender transmitted a packet because it helps understand what's
    // going on on the wire - for TTC-related commands in particular,
    // knowing whether a broadcast came from the GDO itself or from a
    // wall control is useful context. It would also matter for firmware
    // version number, but that isn't part of this feature.
    static inline uint32_t sender_from_fixed(uint64_t fixed) { return fixed & 0xFFFFFFFF; }

    optional<Command> Secplus2::decode_packet(const WirePacket& packet) const
    {
        uint32_t rolling = 0;
        uint64_t fixed = 0;
        uint32_t data = 0;

        int err = decode_wireline(packet, &rolling, &fixed, &data);
        if (err < 0) {
            ESP_LOGW(TAG, "Decode failed (parity error or invalid frame)");
            return { };
        }

        uint16_t cmd = ((fixed >> 24) & 0xf00) | (data & 0xff);
        data &= ~0xf000; // clear parity nibble

        bool mine = (fixed & 0xFFFFFFFF) == this->client_id_;
        ESP_LOG1(TAG, "received%s rolling=%07" PRIx32 " fixed=%010" PRIx64 " data=%08" PRIx32, mine ? LOG_STR_LITERAL(" mine") : LOG_STR_LITERAL(""), rolling, fixed, data);
        if (mine) {
            return { };
        }

        CommandType cmd_type = to_CommandType(cmd, CommandType::UNKNOWN);
        uint8_t nibble = (data >> 8) & 0xff;
        uint8_t byte1 = (data >> 16) & 0xff;
        uint8_t byte2 = (data >> 24) & 0xff;

        ESP_LOG1(TAG, "cmd=%03x (%s) byte2=%02x byte1=%02x nibble=%01x sender=%08" PRIx32, cmd, LOG_STR_ARG(CommandType_to_string(cmd_type)), byte2, byte1, nibble, sender_from_fixed(fixed));

        return Command { cmd_type, nibble, byte1, byte2 };
    }

    void Secplus2::handle_command(const Command& cmd)
    {
        ESP_LOG1(TAG, "Handle command: %s", LOG_STR_ARG(CommandType_to_string(cmd.type)));

        if (cmd.type == CommandType::STATUS) {
            this->last_status_ms_ = App.get_loop_component_start_time();
            this->status_received(cmd);
        } else if (cmd.type == CommandType::LIGHT) {
            this->ratgdo_->received(to_LightAction(cmd.nibble, LightAction::UNKNOWN));
        } else if (cmd.type == CommandType::MOTOR_ON) {
            this->ratgdo_->received(MotorState::ON);
        } else if (cmd.type == CommandType::DOOR_ACTION) {
            auto button_state = (cmd.byte1 & 1) == 1 ? ButtonState::PRESSED : ButtonState::RELEASED;
            this->ratgdo_->received(button_state);
        } else if (cmd.type == CommandType::MOTION) {
            this->ratgdo_->received(MotionState::DETECTED);
        } else if (cmd.type == CommandType::OPENINGS) {
            this->ratgdo_->received(Openings { static_cast<uint16_t>((cmd.byte1 << 8) | cmd.byte2), cmd.nibble });
        } else if (cmd.type == CommandType::TTC_LIMIT) {
            this->ratgdo_->received(TtcLimit { static_cast<uint16_t>((cmd.byte1 << 8) | cmd.byte2) });
        } else if (cmd.type == CommandType::TTC_ACTION) {
            this->ratgdo_->received(TtcAction { cmd.byte1 });
        } else if (cmd.type == CommandType::TTC_COUNTDOWN) {
            this->ratgdo_->received(TtcCountdown { static_cast<uint16_t>((cmd.byte1 << 8) | cmd.byte2) });
        } else if (cmd.type == CommandType::TTC_STATE) {
            this->ratgdo_->received(TtcStateMsg { cmd.byte1 });
        } else if (cmd.type == CommandType::PAIRED_DEVICES) {
            PairedDeviceCount pdc;
            pdc.kind = to_PairedDevice(cmd.nibble, PairedDevice::UNKNOWN);
            if (pdc.kind == PairedDevice::ALL) {
                pdc.count = cmd.byte2;
            } else if (pdc.kind == PairedDevice::REMOTE) {
                pdc.count = cmd.byte2;
            } else if (pdc.kind == PairedDevice::KEYPAD) {
                pdc.count = cmd.byte2;
            } else if (pdc.kind == PairedDevice::WALL_CONTROL) {
                pdc.count = cmd.byte2;
            } else if (pdc.kind == PairedDevice::ACCESSORY) {
                pdc.count = cmd.byte2;
            }
            this->ratgdo_->received(pdc);
        } else if (cmd.type == CommandType::BATTERY_STATUS) {
            this->ratgdo_->received(to_BatteryState(cmd.byte1, BatteryState::UNKNOWN));
        }

        ESP_LOG1(TAG, "Done handle command: %s", LOG_STR_ARG(CommandType_to_string(cmd.type)));
    }

    void Secplus2::send_command(Command command, IncrementRollingCode increment)
    {
        {
            uint8_t data[] = { command.byte2, command.byte1, command.nibble };
            constexpr size_t hex_size = format_hex_pretty_size(3);
            char hex[hex_size];
            ESP_LOGD(TAG, "Send command: %s, data: %s", LOG_STR_ARG(CommandType_to_string(command.type)), format_hex_pretty_to(hex, data, 3));
        }
        if (!this->flags_.transmit_pending) { // have an untransmitted packet
            this->encode_packet(command, this->tx_packet_);
            if (increment == IncrementRollingCode::YES) {
                this->increment_rolling_code_counter();
            }
        } else {
            // unlikely this would happed (unless not connected to GDO), we're ensuring any pending packet
            // is transmitted each loop before doing anyting else
            if (this->transmit_pending_start_ > 0) {
                ESP_LOGW(TAG, "Have untransmitted packet, ignoring command: %s", LOG_STR_ARG(CommandType_to_string(command.type)));
            } else {
                ESP_LOGW(TAG, "Not connected to GDO, ignoring command: %s", LOG_STR_ARG(CommandType_to_string(command.type)));
            }
        }
        this->transmit_packet();
    }

    void Secplus2::encode_packet(Command command, WirePacket& packet)
    {
        auto cmd = static_cast<uint64_t>(command.type);
        uint64_t fixed = ((cmd & ~0xff) << 24) | this->client_id_;
        uint32_t data = (static_cast<uint64_t>(command.byte2) << 24) | (static_cast<uint64_t>(command.byte1) << 16) | (static_cast<uint64_t>(command.nibble) << 8) | (cmd & 0xff);

        ESP_LOG1(TAG, "Encode rolling=%07" PRIx32 " fixed=%010" PRIx64 " data=%08" PRIx32, *this->rolling_code_counter_, fixed, data);
        encode_wireline(*this->rolling_code_counter_, fixed, data, packet);
    }

    bool Secplus2::transmit_packet()
    {
        auto now = micros();

        while (micros() - now < 1300) {
            if (this->rx_pin_->digital_read()) {
                if (!this->flags_.transmit_pending) {
                    this->flags_.transmit_pending = true;
                    this->transmit_pending_start_ = millis();
                    ESP_LOGD(TAG, "Collision detected, waiting to send packet");
                } else if (millis() - this->transmit_pending_start_ >= 5000) {
                    this->transmit_pending_start_ = 0; // to indicate GDO not connected state
                }
                return false;
            }
            delayMicroseconds(100);
        }

        this->print_packet(LOG_STR("Sending packet"), this->tx_packet_);

        this->uart_.transmit_secplus2_preamble();
        this->uart_.write(this->tx_packet_, PACKET_LENGTH);

        this->flags_.transmit_pending = false;
        this->transmit_pending_start_ = 0;
        this->on_command_sent_.trigger();
        return true;
    }

    void Secplus2::increment_rolling_code_counter(int delta)
    {
        this->rolling_code_counter_ = (*this->rolling_code_counter_ + delta) & 0xfffffff;
    }

    void Secplus2::set_rolling_code_counter(uint32_t counter)
    {
        ESP_LOGV(TAG, "Set rolling code counter to %" PRIu32, counter);
        this->rolling_code_counter_ = counter;
    }

    void Secplus2::set_client_id(uint64_t client_id)
    {
        this->client_id_ = client_id & 0xFFFFFFFF;
    }

} // namespace secplus2
} // namespace esphome::ratgdo

// Secplus2's door commands and status decoding (secplus2_door.h); it uses TAG above
#define RATGDO_SECPLUS2_DOOR_IMPL
#include "secplus2_door_impl.h"

namespace esphome::ratgdo::secplus2 {
template class Secplus2Door<Secplus2>;
} // namespace esphome::ratgdo::secplus2

#endif // PROTOCOL_SECPLUSV2
