#pragma once

#ifdef PROTOCOL_DRYCONTACT

#include "esphome/core/defines.h"

#include "esphome/core/gpio.h"
#include "esphome/core/optional.h"

#include "callbacks.h"
#include "common.h"
#include "dry_contact_door.h"
#include "observable.h"
#include "ratgdo_state.h"

namespace esphome::binary_sensor {
class BinarySensor;
}

namespace esphome::ratgdo {
class RATGDOComponent;
}

namespace esphome::ratgdo::dry_contact {

using namespace esphome::gpio;

class DryContact final : public DryContactDoor<DryContact> {
    friend class DryContactDoor<DryContact>;

public:
    void setup_pins(InternalGPIOPin* rx_pin, InternalGPIOPin* tx_pin)
    {
        setup_released_(tx_pin);
        rx_pin->setup();
        rx_pin->pin_mode(gpio::FLAG_INPUT | gpio::FLAG_PULLUP);
    }
    void setup(RATGDOComponent* ratgdo, InternalGPIOPin* rx_pin, InternalGPIOPin* tx_pin);
    void loop();
    void dump_config();
    void on_shutdown() { }

    // The door's state after boot: from the encoder's saved count, or from the limit switches
    void sync();

    void light_action(LightAction action);
    void lock_action(LockAction action);

    // The limit switches; both are set before setup() runs
    void set_open_sensor(RATGDOComponent* ratgdo, binary_sensor::BinarySensor* sensor);
    void set_close_sensor(RATGDOComponent* ratgdo, binary_sensor::BinarySensor* sensor);

    // Both start released, as the single button's pin does (setup_pins()): at its idle level, an inverted pin too
    void set_discrete_open_pin(InternalGPIOPin* pin)
    {
        this->discrete_open_pin_ = pin;
        setup_released_(pin);
    }

    void set_discrete_close_pin(InternalGPIOPin* pin)
    {
        this->discrete_close_pin_ = pin;
        setup_released_(pin);
    }

    // The opener has separate Open and Close terminals wired to the discrete outputs
    void set_discrete_controls(bool discrete) { this->discrete_controls_ = discrete; }

protected:
    static void setup_released_(InternalGPIOPin* pin)
    {
        // Level first: ESP32 drives the pin as soon as it is an output, and an inverted one would press briefly
        pin->digital_write(false);
        setup_output_pin(pin, false);
    }

    // First: it fills the padding after DryContactDoor's small members
    bool discrete_controls_ { false };

    // Pointers (4-byte aligned)
    InternalGPIOPin* rx_pin_;
    InternalGPIOPin* tx_pin_;
    InternalGPIOPin* discrete_open_pin_ { nullptr };
    InternalGPIOPin* discrete_close_pin_ { nullptr };
    RATGDOComponent* ratgdo_;
    // Null with an encoder, which shows the door without them
    binary_sensor::BinarySensor* open_sensor_ { nullptr };
    binary_sensor::BinarySensor* close_sensor_ { nullptr };
};

} // namespace esphome::ratgdo::dry_contact

#endif // PROTOCOL_DRYCONTACT
