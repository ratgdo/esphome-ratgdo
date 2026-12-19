#pragma once

#ifdef PROTOCOL_DRYCONTACT

#include "esphome/core/defines.h"

#include "esphome/core/gpio.h"
#include "esphome/core/optional.h"

#include "callbacks.h"
#include "dry_contact_door.h"
#include "observable.h"
#include "protocol.h"
#include "ratgdo_state.h"

namespace esphome {

class Scheduler;

} // namespace esphome

namespace esphome::ratgdo {
namespace dry_contact {

    using namespace esphome::ratgdo::protocol;
    using namespace esphome::gpio;

    class DryContact final : public DryContactDoor<DryContact> {
        friend class DryContactDoor<DryContact>;

    public:
        void setup(RATGDOComponent* ratgdo, Scheduler* scheduler,
            InternalGPIOPin* rx_pin, InternalGPIOPin* tx_pin);
        void loop();
        void dump_config();
        void on_shutdown() { }

        void sync();

        void light_action(LightAction action);
        void lock_action(LockAction action);

        void set_discrete_open_pin(InternalGPIOPin* pin)
        {
            this->discrete_open_pin_ = pin;
            this->discrete_open_pin_->setup();
            this->discrete_open_pin_->pin_mode(gpio::FLAG_OUTPUT);
        }

        void set_discrete_close_pin(InternalGPIOPin* pin)
        {
            this->discrete_close_pin_ = pin;
            this->discrete_close_pin_->setup();
            this->discrete_close_pin_->pin_mode(gpio::FLAG_OUTPUT);
        }

        // The opener has separate Open and Close terminals wired to the discrete outputs
        void set_discrete_controls(bool discrete) { this->discrete_controls_ = discrete; }

        Result call(Args args);

        const Traits& traits() const { return this->traits_; }

    protected:
        // Pointers first (4-byte aligned)
        InternalGPIOPin* tx_pin_;
        InternalGPIOPin* rx_pin_;
        InternalGPIOPin* discrete_open_pin_ { nullptr };
        InternalGPIOPin* discrete_close_pin_ { nullptr };
        RATGDOComponent* ratgdo_;
        Scheduler* scheduler_;

        // Traits (likely aligned structure)
        Traits traits_;

        // Learned obstruction pulse rate, see DryContactDoor::beam_break()
        float pulse_average_ { 0 }; // pulses per check period, 0 until learned
        float pulse_sum_ { 0 };
        float low_sum_ { 0 }; // of the checks since the latest run of beam breaks began
        uint32_t low_history_ { 0 }; // one bit per recent closing check, set for a beam break

        // Small members grouped at the end
        uint8_t pulse_checks_ { 0 };
        uint16_t low_checks_ { 0 };
        DoorState door_state_;
        struct {
            uint8_t open_limit_reached : 1;
            uint8_t last_open_limit : 1;
            uint8_t close_limit_reached : 1;
            uint8_t last_close_limit : 1;
            uint8_t reserved : 4; // Reserved for future use
        } limits_;
        bool discrete_controls_ { false };
    };

} // namespace dry_contact
} // namespace esphome::ratgdo

#endif // PROTOCOL_DRYCONTACT
