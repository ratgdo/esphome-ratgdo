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
    // Whether OPEN or CLOSE drives an output of its own; without one it is a press of the single
    // button, which a stopped opener answers by reversing its last move
    bool has_output_for(DoorAction action)
    {
        return (action == DoorAction::OPEN && this->host_()->discrete_open_pin_ != nullptr)
            || (action == DoorAction::CLOSE && this->host_()->discrete_close_pin_ != nullptr);
    }

protected:
    Host* host_() { return static_cast<Host*>(this); }
};

} // namespace esphome::ratgdo::dry_contact

#endif // PROTOCOL_DRYCONTACT
