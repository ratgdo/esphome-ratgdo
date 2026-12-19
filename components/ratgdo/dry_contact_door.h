#pragma once

#ifdef PROTOCOL_DRYCONTACT

#include "ratgdo_state.h"

namespace esphome::ratgdo::dry_contact {

// The limit switch and door action handling of DryContact, split out so unit tests can build it
// against a fake host instead of ESPHome, as DoorControl is for RATGDOComponent. Host is the class
// that derives from this one (CRTP): DryContact on the device. The state still lives in Host. The
// definitions are in dry_contact_door_impl.h, compiled once in dry_contact.cpp.
template <typename Host>
class DryContactDoor {
public:
    void door_action(DoorAction action);
    void set_open_limit(bool state);
    void set_close_limit(bool state);
    void send_door_state();
    // Whether an obstruction check of an awake sensor, with pulses_per_check pulses per check
    // period, is a brief beam break (see dry_contact_door_impl.h); learn: the check had enough
    // pulses to count as clear, so it can go into the learned pulse rate
    bool beam_break(float pulses_per_check, bool learn);
    // Whether OPEN or CLOSE drives an opener input of its own (discrete_controls); otherwise it is
    // a press of the single button, which a stopped opener answers by reversing its last move.
    // The board's discrete outputs are configured either way, so a pin alone does not say
    bool has_output_for(DoorAction action)
    {
        return this->host_()->discrete_controls_
            && ((action == DoorAction::OPEN && this->host_()->discrete_open_pin_ != nullptr)
                || (action == DoorAction::CLOSE && this->host_()->discrete_close_pin_ != nullptr));
    }

protected:
    static constexpr float BEAM_BREAK_MARGIN = 3; // pulses per check below the learned rate
    static constexpr uint8_t PULSE_AVERAGE_CHECKS = 40; // checks per block average, about 2 s

    Host* host_() { return static_cast<Host*>(this); }
};

} // namespace esphome::ratgdo::dry_contact

#endif // PROTOCOL_DRYCONTACT
