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

namespace esphome::ratgdo {
class RATGDOComponent;
}

namespace esphome::ratgdo::dry_contact {

using namespace esphome::gpio;

class DryContact final : public DryContactDoor<DryContact> {
    friend class DryContactDoor<DryContact>;

public:
    void setup(RATGDOComponent* ratgdo, InternalGPIOPin* rx_pin, InternalGPIOPin* tx_pin);
    void loop();
    void dump_config();
    void on_shutdown() { }

    void sync();

    void light_action(LightAction action);
    void lock_action(LockAction action);

    // Both start released: at its idle level, an inverted pin too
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

    // Pointers first (4-byte aligned)
    InternalGPIOPin* tx_pin_;
    InternalGPIOPin* discrete_open_pin_ { nullptr };
    InternalGPIOPin* discrete_close_pin_ { nullptr };
    RATGDOComponent* ratgdo_;

    // Small members grouped at the end
    bool discrete_controls_ { false };
};

} // namespace esphome::ratgdo::dry_contact

#endif // PROTOCOL_DRYCONTACT
