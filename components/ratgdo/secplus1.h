#pragma once

#ifdef PROTOCOL_SECPLUSV1

#include <queue>
#include <type_traits>
#include <utility>

#include "esphome/core/gpio.h"
#include "esphome/core/hal.h"
#include "esphome/core/optional.h"
#include "ratgdo_uart.h"

#include "callbacks.h"
#include "common.h"
#include "observable.h"
#include "ratgdo_state.h"
#include "secplus1_door.h"
#include "secplus1_receive.h"
#include "secplus1_transmit.h"

namespace esphome::ratgdo {
class RATGDOComponent;
}

namespace esphome::ratgdo::secplus1 {

class Secplus1 final : public Secplus1Door<Secplus1>, public Secplus1Receive<Secplus1>, public Secplus1Transmit<Secplus1> {
    friend class Secplus1Door<Secplus1>;
    friend class Secplus1Receive<Secplus1>;
    friend class Secplus1Transmit<Secplus1>;

public:
    void setup_pins(InternalGPIOPin* rx_pin, InternalGPIOPin*)
    {
#ifndef USE_ESP8266 // the uart: block already set both pins up
        // RatgdoUART::begin() drives TX low itself
        rx_pin->setup();
        rx_pin->pin_mode(gpio::FLAG_INPUT | gpio::FLAG_PULLUP);
#endif
    }
    void setup(RATGDOComponent* ratgdo, InternalGPIOPin* rx_pin, InternalGPIOPin* tx_pin);
    void loop();
    void dump_config();
    void on_shutdown();

    void sync();

    void lock_action(LockAction action);

    // methods not used by secplus1
    void set_discrete_open_pin(InternalGPIOPin* pin) { }
    void set_discrete_close_pin(InternalGPIOPin* pin) { }
    void set_discrete_controls(bool discrete) { }

protected:
    void print_rx_packet(const RxPacket& packet) const;
    optional<RxCommand> decode_packet(const RxPacket& packet) const;

    void transmit_byte(uint32_t value);
    // Two 1-byte members first: they fill the padding after Secplus1Door's light fields
    WallPanelEmulationState wall_panel_emulation_state_ { WallPanelEmulationState::WAITING };
    struct {
        uint8_t door_moving : 1;
        uint8_t wall_panel_starting : 1;
        uint8_t is_0x37_panel : 1;
        uint8_t rx_reading_msg : 1;
        uint8_t held : 3; // presses out whose release is not: Secplus1Transmit::held_bit_()
        uint8_t reserved : 1; // Reserved for future use
    } flags_ { 0 };

    RATGDOComponent* ratgdo_;

    // 4-byte members
    uint32_t wall_panel_emulation_start_ { 0 };
    uint32_t last_rx_ { 0 };
    uint32_t last_tx_ { 0 };
    uint32_t last_status_query_ { 0 };

    // Larger structures
    std::priority_queue<TxCommand, std::vector<TxCommand>, FirstToSend> pending_tx_;
    RatgdoUART uart_;
    OnceCallbacks<void(DoorState)> on_door_state_;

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
};

} // namespace esphome::ratgdo::secplus1

#endif // PROTOCOL_SECPLUSV1
