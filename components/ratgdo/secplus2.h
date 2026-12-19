#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "esphome/core/application.h"
#include "esphome/core/optional.h"
#include "ratgdo_uart.h"

#include "callbacks.h"
#include "common.h"
#include "observable.h"
#include "protocol.h"
#include "ratgdo_state.h"
#include "secplus2_door.h"

namespace esphome {

class Scheduler;

} // namespace esphome

namespace esphome::ratgdo {
class RATGDOComponent;

namespace secplus2 {

    using namespace esphome::ratgdo::protocol;

    static const uint8_t PACKET_LENGTH = 19;
    static constexpr uint32_t STATUS_WATCHDOG_TIMEOUT = 360000; // 6 min. status updates are normally every ~5 min
    static constexpr uint32_t STATUS_WATCHDOG_POLL = 60000; // check once per minute
    typedef uint8_t WirePacket[PACKET_LENGTH];

    class Secplus2 final : public Secplus2Door<Secplus2> {
        friend class Secplus2Door<Secplus2>;

    public:
        void setup(RATGDOComponent* ratgdo, Scheduler* scheduler, InternalGPIOPin* rx_pin, InternalGPIOPin* tx_pin);
        // Inline, so an idle pass (nothing queued, nothing received) makes no call
        void loop()
        {
            // A pass that sends or finds the line busy reads on the next one. A stamp later than the
            // loop time counts as 0 ms old (ms_since)
            if (this->has_queued_packet() && !this->transmit_queued(this->loop_time())) {
                return;
            }
            // Mid-message, read_command() also drops a packet whose rest never came
            if (this->flags_.rx_reading_msg || this->uart_.may_have_data()) {
                this->receive_();
            }
        }
        void dump_config();
        void on_shutdown();

        void sync();

        void light_action(LightAction action);
        void lock_action(LockAction action);

        Result call(Args args);

        const Traits& traits() const { return this->traits_; }

        // methods not used by secplus2
        void set_open_limit(bool state) { }
        void set_close_limit(bool state) { }
        void set_discrete_open_pin(InternalGPIOPin* pin) { }
        void set_discrete_close_pin(InternalGPIOPin* pin) { }
        void set_discrete_controls(bool discrete) { }

    protected:
        void increment_rolling_code_counter(int delta = 1);
        void set_rolling_code_counter(uint32_t counter);
        void set_client_id(uint64_t client_id);

        void receive_();
        optional<Command> read_command();
        void handle_command(const Command& cmd);

        void encode_packet(Command cmd, uint32_t rolling_code, WirePacket& packet);
        bool transmit_packet(const Command& cmd, uint32_t rolling_code);
        uint32_t rolling_code() const { return *this->rolling_code_counter_; }
        void wake_loop();
        // Commands are queued and sent from loop() or scheduler callbacks, where this is current
        uint32_t loop_time() const { return App.get_loop_component_start_time(); }

        void print_packet(const esphome::LogString* prefix, const WirePacket& packet) const;
        optional<Command> decode_packet(const WirePacket& packet) const;

        void sync_helper();
        void start_status_watchdog();

        // 8-byte member first (may require 8-byte alignment on some 32-bit systems)
        uint64_t client_id_ { 0x539 };

        // Pointers (4-byte aligned)
        InternalGPIOPin* tx_pin_;
        InternalGPIOPin* rx_pin_;
        RATGDOComponent* ratgdo_;
        Scheduler* scheduler_;

        // 4-byte members
        uint32_t rx_msg_start_ { 0 };
        uint32_t rx_last_read_ { 0 };
        uint32_t last_status_ms_ { 0 };
        uint32_t sync_start_ { 0 };
        uint32_t sync_delay_ { 0 };

        // Larger structures
        single_observable<uint32_t> rolling_code_counter_ { 0 };
        Traits traits_;
        RatgdoUART uart_;

        // 19-byte array
        WirePacket rx_packet_;

        // Small members at the end
        uint16_t rx_byte_count_ { 0 };
        uint8_t sync_tries_ { 0 };
        struct {
            uint8_t rx_reading_msg : 1;
            uint8_t reserved : 7; // Reserved for future use
        } flags_ { 0 };
    };
} // namespace secplus2
} // namespace esphome::ratgdo

#endif // PROTOCOL_SECPLUSV2
