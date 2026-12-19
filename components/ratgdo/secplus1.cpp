
#ifdef PROTOCOL_SECPLUSV1

#include "secplus1.h"
#include "ratgdo.h"

#include "common.h"
#include "esphome/core/gpio.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "esphome/core/scheduler.h"

namespace esphome::ratgdo {
namespace secplus1 {

    using namespace scheduler_ids;
    ESPHOME_LOG_TAG(TAG, "ratgdo_secplus1");
    static constexpr uint32_t DOOR_STATE_CALLBACK_TIMEOUT = 2000;
    // How long the bus must stay silent after boot before we conclude no wall
    // panel is actively transmitting and allow our first transmit. A present,
    // running panel is heard within milliseconds, so this only delays the
    // first command on a silent bus.
    static constexpr uint32_t BUS_QUIET_GRACE_MS = 2000;

    void Secplus1::setup(RATGDOComponent* ratgdo, Scheduler* scheduler, InternalGPIOPin* rx_pin, InternalGPIOPin* tx_pin)
    {
        this->ratgdo_ = ratgdo;
        this->scheduler_ = scheduler;
        this->tx_pin_ = tx_pin;
        this->rx_pin_ = rx_pin;

#ifdef USE_ESP8266
        this->uart_.begin(ratgdo->get_uart(), rx_pin, tx_pin);
#else
        this->uart_.begin(1200, RATGDO_UART_8E1, rx_pin->get_pin(), tx_pin->get_pin(), true);
#endif

        // Anchor the quiet-bus grace window at listen start so it measures
        // actual listening time; sync() re-anchors it shortly after.
        this->wall_panel_emulation_start_ = millis();

        this->traits_.set_features(HAS_DOOR_STATUS | HAS_LIGHT_TOGGLE | HAS_LOCK_TOGGLE);
    }

    void Secplus1::loop()
    {
        auto rx_cmd = this->read_command();
        if (rx_cmd) {
            this->handle_command(rx_cmd.value());
        }
        auto tx_cmd = this->pending_tx();
        if (
            // After boot, wait until we've heard the wall panel before transmitting,
            // so we slot into the bus instead of colliding with an in-progress
            // message. If the bus stays silent past the grace period there is no
            // active panel (none installed, or it is still booting) and it is safe
            // to transmit — without this, a no-panel setup would hold its first
            // command until emulation engages (~35s after boot).
            (this->last_rx_ != 0 || millis() - this->wall_panel_emulation_start_ > BUS_QUIET_GRACE_MS) && (millis() - this->last_tx_) > 200 && // don't send twice in a period
            (millis() - this->last_rx_) > 50 && // time to send it
            tx_cmd && // have pending command
            !(this->flags_.is_0x37_panel && tx_cmd.value() == CommandType::TOGGLE_LOCK_PRESS) && this->wall_panel_emulation_state_ != WallPanelEmulationState::RUNNING) {
            this->do_transmit_if_pending();
        }
    }

    void Secplus1::dump_config()
    {
        ESP_LOGCONFIG(TAG, "  Protocol: SEC+ v1");
    }

    void Secplus1::on_shutdown()
    {
        this->uart_.on_shutdown();
    }

    void Secplus1::sync()
    {
        this->start_wall_panel_search();

        this->ratgdo_->set_timeout(45000, [this] {
            if (this->door_state == DoorState::UNKNOWN) {
                ESP_LOGW(TAG, "Triggering sync failed actions.");
                this->ratgdo_->sync_failed = true;
            }
        });
    }

    void Secplus1::light_action(LightAction action)
    {
        ESP_LOG1(TAG, "Light action: %s", LOG_STR_ARG(LightAction_to_string(action)));
        if (action == LightAction::UNKNOWN) {
            return;
        }
        if (
            action == LightAction::TOGGLE || (action == LightAction::ON && this->light_state == LightState::OFF) || (action == LightAction::OFF && this->light_state == LightState::ON)) {
            // Record when the command was issued so QUERY_OTHER_STATUS can
            // briefly ignore stale readback and not bounce the reported state.
            this->light_command_at_ = millis();
            this->toggle_light();
        }
    }

    void Secplus1::lock_action(LockAction action)
    {
        ESP_LOG1(TAG, "Lock action: %s", LOG_STR_ARG(LockAction_to_string(action)));
        if (action == LockAction::UNKNOWN) {
            return;
        }
        if (
            action == LockAction::TOGGLE || (action == LockAction::LOCK && this->lock_state == LockState::UNLOCKED) || (action == LockAction::UNLOCK && this->lock_state == LockState::LOCKED)) {
            this->toggle_lock();
        }
    }

    void Secplus1::toggle_light()
    {
        this->enqueue_transmit(CommandType::TOGGLE_LIGHT_PRESS);
    }

    void Secplus1::toggle_lock()
    {
        this->enqueue_transmit(CommandType::TOGGLE_LOCK_PRESS);
    }

    Result Secplus1::call(Args args)
    {
        return { };
    }

    optional<RxCommand> Secplus1::read_command()
    {
        if (!this->flags_.rx_reading_msg) {
            while (this->uart_.available()) {
                uint8_t ser_byte = this->uart_.read();
                this->last_rx_ = millis();
#ifdef USE_ESP8266
                if (this->is_echo_(ser_byte))
                    continue;
#endif

                if (ser_byte < 0x30 || ser_byte > 0x3A) {
                    char hex[format_hex_pretty_size(1)];
                    ESP_LOG1(TAG, "Ignoring byte [%s]", format_hex_pretty_to(hex, &ser_byte, 1));
                    this->rx_byte_count_ = 0;
                    continue;
                }
                this->rx_packet_[this->rx_byte_count_++] = ser_byte;
                this->flags_.rx_reading_msg = true;

                if (ser_byte == 0x37 || (ser_byte >= 0x30 && ser_byte <= 0x35)) {
                    this->rx_packet_[this->rx_byte_count_++] = 0;
                    this->flags_.rx_reading_msg = false;
                    this->rx_byte_count_ = 0;
                    this->print_rx_packet(this->rx_packet_);
                    return this->decode_packet(this->rx_packet_);
                }

                break;
            }
        }
        if (this->flags_.rx_reading_msg) {
            while (this->uart_.available()) {
                uint8_t ser_byte = this->uart_.read();
                this->last_rx_ = millis();
#ifdef USE_ESP8266
                if (this->is_echo_(ser_byte))
                    continue;
#endif

                if (ser_byte >= 0x30 && ser_byte <= 0x3A) {
                    {
                        char hex[format_hex_pretty_size(1)];
                        ESP_LOG1(TAG, "Discard incomplete packet: [%s ...]", format_hex_pretty_to(hex, &this->rx_packet_[0], 1));
                    }
                    this->rx_packet_[0] = ser_byte;
                    this->rx_byte_count_ = 1;
                    if (ser_byte == 0x37 || (ser_byte >= 0x30 && ser_byte <= 0x35)) {
                        this->rx_packet_[this->rx_byte_count_++] = 0;
                        this->flags_.rx_reading_msg = false;
                        this->rx_byte_count_ = 0;
                        this->print_rx_packet(this->rx_packet_);
                        return this->decode_packet(this->rx_packet_);
                    }
                    continue;
                }

                this->rx_packet_[this->rx_byte_count_++] = ser_byte;

                if (this->rx_byte_count_ == RX_LENGTH) {
                    this->flags_.rx_reading_msg = false;
                    this->rx_byte_count_ = 0;
                    this->print_rx_packet(this->rx_packet_);
                    return this->decode_packet(this->rx_packet_);
                }
            }

            if (millis() - this->last_rx_ > 100) {
                // if we have a partial packet and it's been over 100ms since last byte was read,
                // the rest is not coming (a full packet should be received in ~20ms),
                // discard it so we can read the following packet correctly
                {
                    char hex[format_hex_pretty_size(1)];
                    ESP_LOGW(TAG, "Discard incomplete packet: [%s ...]", format_hex_pretty_to(hex, &this->rx_packet_[0], 1));
                }
                this->flags_.rx_reading_msg = false;
                this->rx_byte_count_ = 0;
            }
        }

        return { };
    }

    void Secplus1::print_rx_packet(const RxPacket& packet) const
    {
        constexpr size_t hex_size = format_hex_pretty_size(RX_LENGTH);
        char hex[hex_size];
        ESP_LOG1(TAG, "Received packet: [%s]", format_hex_pretty_to(hex, packet, RX_LENGTH));
    }

    void Secplus1::print_tx_packet(const TxPacket& packet) const
    {
        constexpr size_t hex_size = format_hex_pretty_size(TX_LENGTH);
        char hex[hex_size];
        ESP_LOG1(TAG, "Sending packet: [%s]", format_hex_pretty_to(hex, packet, TX_LENGTH));
    }

    optional<RxCommand> Secplus1::decode_packet(const RxPacket& packet) const
    {
        CommandType cmd_type = to_CommandType(packet[0], CommandType::UNKNOWN);
        return RxCommand { cmd_type, packet[1] };
    }

    // unknown meaning of observed command-responses:
    // 40 00 and 40 80
    // 53 01
    // C0 3F
    // F8 3F
    // FE 3F

    bool Secplus1::do_transmit_if_pending()
    {
        auto cmd = this->pop_pending_tx();
        if (cmd) {
            if (cmd.value() == CommandType::TOGGLE_LIGHT_PRESS || cmd.value() == CommandType::TOGGLE_LIGHT_RELEASE) {
                // Key the readback-suppression window to the actual send time of
                // the last light byte — transmission can lag the request when the
                // bus is busy, and the window must not expire before the opener
                // has seen the full press/release sequence.
                this->light_command_at_ = millis();
            }
            this->enqueue_command_pair(cmd.value());
            this->transmit_byte(static_cast<uint32_t>(cmd.value()));
        }
        return cmd.has_value();
    }

    void Secplus1::enqueue_command_pair(CommandType cmd)
    {
        auto now = millis();
        if (cmd == CommandType::TOGGLE_DOOR_PRESS) {
            this->enqueue_transmit(CommandType::TOGGLE_DOOR_RELEASE, now + 500);
        } else if (cmd == CommandType::TOGGLE_LIGHT_PRESS) {
            // On some Security+1 openers a single light press + single release
            // (~500ms apart) does not produce a stable toggle: the light flips,
            // then reverts. The HomeKit ratgdo firmware sends the press followed
            // by >= 2 releases, and a real wall panel transmits the release state
            // continuously. Send a second release to match that and get one
            // reliable toggle.
            this->enqueue_transmit(CommandType::TOGGLE_LIGHT_RELEASE, now + 250);
            this->enqueue_transmit(CommandType::TOGGLE_LIGHT_RELEASE, now + 500);
        } else if (cmd == CommandType::TOGGLE_LOCK_PRESS) {
            this->enqueue_transmit(CommandType::TOGGLE_LOCK_RELEASE, now + 3500);
        };
    }

    void Secplus1::enqueue_transmit(CommandType cmd, uint32_t time)
    {
        if (time == 0) {
            time = millis();
        }
        this->pending_tx_.push(TxCommand { cmd, time });
    }

    optional<CommandType> Secplus1::pending_tx()
    {
        if (this->pending_tx_.empty()) {
            return { };
        }
        auto cmd = this->pending_tx_.top();
        if (cmd.time > millis()) {
            return { };
        }
        return cmd.request;
    }

    optional<CommandType> Secplus1::pop_pending_tx()
    {
        auto cmd = this->pending_tx();
        if (cmd) {
            this->pending_tx_.pop();
        }
        return cmd;
    }

    void Secplus1::transmit_byte(uint32_t value)
    {
#ifdef USE_ESP8266
        // Bytes already waiting are read before the echo
        int waiting = this->uart_.available();
        this->echo_after_ = waiting > UINT8_MAX ? UINT8_MAX : waiting;
#endif
        this->uart_.write(value);
        this->last_tx_ = millis();
#ifdef USE_ESP8266
        // The line echoes what we send. EspSoftwareSerial kept receive off while sending all but the query bytes, so
        // their echo was never read; drop it here the same way.
        bool query = (value == 0x38) || (value == 0x39) || (value == 0x3A);
        this->echo_byte_ = query ? 0 : static_cast<uint8_t>(value);
#endif
        uint8_t byte_val = static_cast<uint8_t>(value);
        char hex[format_hex_pretty_size(1)];
        ESP_LOGD(TAG, "Sent byte: [%s]", format_hex_pretty_to(hex, &byte_val, 1));
    }

#ifdef USE_ESP8266
    bool Secplus1::is_echo_(uint8_t ser_byte)
    {
        // The write blocks until sent, so on this half-duplex line the echo is the first byte read after those already
        // waiting, however late the loop reads it. 0 marks no pending echo; a received 0x00 is a real reply.
        if (this->echo_byte_ == 0)
            return false;
        if (this->echo_after_ > 0) {
            this->echo_after_--;
            return false;
        }
        bool echo = ser_byte == this->echo_byte_;
        this->echo_byte_ = 0;
        return echo;
    }
#endif

} // namespace secplus1
} // namespace esphome::ratgdo

// Secplus1's door sequencing (secplus1_door.h); it uses TAG and the constants above
#define RATGDO_SECPLUS1_DOOR_IMPL
#include "secplus1_door_impl.h"

namespace esphome::ratgdo::secplus1 {
template class Secplus1Door<Secplus1>;
} // namespace esphome::ratgdo::secplus1

#endif // PROTOCOL_SECPLUSV1
