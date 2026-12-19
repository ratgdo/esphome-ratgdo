#pragma once

#ifdef PROTOCOL_SECPLUSV2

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

    // Named values for TTC_ACTION message's byte1 - Found two that do something.
    // Other values seem to be silently ignored by the GDO.
    //
    // Values are prefixed with TTC_ (unlike other enums in this file) because
    // plain names can collide with #define macros in vendored ESP32 core
    // headers on boards using framework: arduino - enum class scoping
    // doesn't protect against the preprocessor, which substitutes any
    // matching macro name wherever it appears as a token, including inside
    // this ENUM_SPARSE() invocation.
    ENUM_SPARSE(TtcActionCode, uint8_t,
        (TTC_TOGGLE, 0x04), // pause/resume the countdown (HOLD <-> COUNTING/READY)
        (TTC_DISABLE, 0x05)) // disable TTC entirely

    inline bool operator==(const uint8_t val, const TtcActionCode& code) { return val == static_cast<uint8_t>(code); }
    inline bool operator==(const TtcActionCode& code, const uint8_t val) { return val == static_cast<uint8_t>(code); }

    // Named values for TTC_STATE message's byte1. (All are sent by GDO, except for 1.)
    // See TtcActionCode above for why these are TTC_-prefixed.
    ENUM_SPARSE(TtcStateCode, uint8_t,
        (TTC_UNKNOWN, 0),
        (TTC_WALL_CONTROL_ACK, 0x01), // sent by a wall control acknowledging a TTC_STATE broadcast
        (TTC_ENABLED_COUNTING, 0x02), // TTC is configured and counting down
        (TTC_DISABLED, 0x09), // TTC is disabled (limit is set to 0)
        (TTC_ENABLED_HOLDING, 0x0a), // TTC is configured, but on hold
        (TTC_CLOSING_ALERT, 0x0b), // Countdown ended, light-flash/beeper warning pre-close period
        (TTC_ENABLED_READY, 0x0c), // TTC is configured, but not running
        (TTC_INITIALIZING_ENABLED, 0x0d), // TTC starting up, will end up enabled. Transitions to ENABLED_* later.
        (TTC_INITIALIZING_DISABLED, 0x0e)) // Same as TTC_INITIALIZING_ENABLED, but transitions to TTC_DISABLED later.

    inline bool operator==(const uint8_t val, const TtcStateCode& code) { return val == static_cast<uint8_t>(code); }
    inline bool operator==(const TtcStateCode& code, const uint8_t val) { return val == static_cast<uint8_t>(code); }

    class Secplus2 final : public Secplus2Door<Secplus2> {
        friend class Secplus2Door<Secplus2>;

    public:
        void setup(RATGDOComponent* ratgdo, Scheduler* scheduler, InternalGPIOPin* rx_pin, InternalGPIOPin* tx_pin);
        void loop();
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

        optional<Command> read_command();
        void handle_command(const Command& cmd);

        void send_command(Command cmd, IncrementRollingCode increment = IncrementRollingCode::YES);
        // Keep Secplus2Door's overload that takes a sent callback visible here
        using Secplus2Door<Secplus2>::send_command;
        void encode_packet(Command cmd, WirePacket& packet);
        bool transmit_packet();

        void query_status();
        void query_openings();
        void send_ttc_action(TtcActionCode action);
        void query_ttc_state();
        void query_ttc_limit();
        void set_ttc_limit(uint16_t seconds);
        void query_ttc_countdown();
        void query_paired_devices();
        void query_paired_devices(PairedDevice kind);
        void clear_paired_devices(PairedDevice kind);
        void activate_learn();
        void inactivate_learn();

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
        uint32_t transmit_pending_start_ { 0 };
        uint32_t rx_msg_start_ { 0 };
        uint32_t rx_last_read_ { 0 };
        uint32_t last_status_ms_ { 0 };
        uint32_t sync_start_ { 0 };
        uint32_t sync_delay_ { 0 };

        // Larger structures
        single_observable<uint32_t> rolling_code_counter_ { 0 };
        OnceCallbacks<void()> on_command_sent_;
        Traits traits_;
        RatgdoUART uart_;

        // 19-byte arrays
        WirePacket tx_packet_;
        WirePacket rx_packet_;

        // Small members at the end
        uint16_t rx_byte_count_ { 0 };
        LearnState learn_state_ { LearnState::UNKNOWN };
        uint8_t sync_tries_ { 0 };
        struct {
            uint8_t transmit_pending : 1;
            uint8_t rx_reading_msg : 1;
            uint8_t reserved : 6; // Reserved for future use
        } flags_ { 0 };
    };
} // namespace secplus2
} // namespace esphome::ratgdo

#endif // PROTOCOL_SECPLUSV2
