#pragma once

#ifdef PROTOCOL_SECPLUSV1

#include <queue>
#include <type_traits>
#include <utility>

#include "esphome/core/hal.h"
#include "esphome/core/optional.h"
#include "ratgdo_uart.h"

#include "callbacks.h"
#include "observable.h"
#include "protocol.h"
#include "ratgdo_state.h"
#include "secplus1_door.h"

namespace esphome {

class Scheduler;

} // namespace esphome

namespace esphome::ratgdo {
namespace secplus1 {

    using namespace esphome::ratgdo::protocol;

    static const uint8_t RX_LENGTH = 2;
    typedef uint8_t RxPacket[RX_LENGTH];

    static const uint8_t TX_LENGTH = 2;
    typedef uint8_t TxPacket[TX_LENGTH];

    static const TxPacket toggle_door = { 0x30, 0x31 };
    static const TxPacket toggle_light = { 0x32, 0x33 };
    static const TxPacket toggle_lock = { 0x34, 0x35 };

    struct TxCommand {
        CommandType request;
        uint32_t time;
    };

    struct FirstToSend {
        bool operator()(const TxCommand l, const TxCommand r) const { return l.time > r.time; }
    };

    class Secplus1 final : public Secplus1Door<Secplus1> {
        friend class Secplus1Door<Secplus1>;

    public:
        void setup(RATGDOComponent* ratgdo, Scheduler* scheduler, InternalGPIOPin* rx_pin, InternalGPIOPin* tx_pin);
        void loop();
        void dump_config();
        void on_shutdown();

        void sync();

        void lock_action(LockAction action);

        Result call(Args args);

        const Traits& traits() const { return this->traits_; }

        // methods not used by secplus1
        void set_open_limit(bool state) { }
        void set_close_limit(bool state) { }
        void set_discrete_open_pin(InternalGPIOPin* pin) { }
        void set_discrete_close_pin(InternalGPIOPin* pin) { }
        void set_discrete_controls(bool discrete) { }

    protected:
        optional<RxCommand> read_command();

        void print_rx_packet(const RxPacket& packet) const;
        void print_tx_packet(const TxPacket& packet) const;
        optional<RxCommand> decode_packet(const RxPacket& packet) const;

        void enqueue_transmit(CommandType cmd, uint32_t time = 0);
        optional<CommandType> pending_tx();
        optional<CommandType> pop_pending_tx();
        bool do_transmit_if_pending();
        void transmit_byte(uint32_t value);
#ifdef USE_ESP8266
        bool is_echo_(uint8_t ser_byte);
#endif

        void toggle_lock();
        void query_status();

        // Pointers first (4-byte aligned)
        InternalGPIOPin* tx_pin_;
        InternalGPIOPin* rx_pin_;
        RATGDOComponent* ratgdo_;
        Scheduler* scheduler_;

        // 4-byte members
        uint32_t wall_panel_emulation_start_ { 0 };
        uint32_t last_rx_ { 0 };
        uint32_t last_tx_ { 0 };
        uint32_t last_status_query_ { 0 };
        uint32_t light_command_at_ { 0 }; // start of the light settle window, 0 for none

        // Larger structures
        std::priority_queue<TxCommand, std::vector<TxCommand>, FirstToSend> pending_tx_;
        RatgdoUART uart_;
        OnceCallbacks<void(DoorState)> on_door_state_;
        Traits traits_;

        // rx parsing state
        RxPacket rx_packet_;
        uint16_t rx_byte_count_ { 0 };

        // Group all 1-byte members at the end to minimize padding
        LightState light_state { LightState::UNKNOWN };
        LockState lock_state { LockState::UNKNOWN };
#ifdef USE_ESP8266
        uint8_t echo_byte_ { 0 }; // last sent byte whose echo is dropped, 0 for none
        uint8_t echo_after_ { 0 }; // unread bytes received before that send, read before the echo
#endif
        DoorState door_state { DoorState::UNKNOWN };
        LightState maybe_light_state { LightState::UNKNOWN };
        LockState maybe_lock_state { LockState::UNKNOWN };
        DoorState maybe_door_state { DoorState::UNKNOWN };
        WallPanelEmulationState wall_panel_emulation_state_ { WallPanelEmulationState::WAITING };
        uint8_t light_presses_queued_ { 0 };
#ifndef USE_ESP8266
        bool light_press_echo_ { false }; // a light press went out and its echo is not read yet
#endif
        struct {
            uint8_t door_moving : 1;
            uint8_t wall_panel_starting : 1;
            uint8_t is_0x37_panel : 1;
            uint8_t rx_reading_msg : 1;
            uint8_t reserved : 4; // Reserved for future use
        } flags_ { 0 };
    };

} // namespace secplus1
} // namespace esphome::ratgdo

#endif // PROTOCOL_SECPLUSV1
