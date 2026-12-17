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

protected:
    Host* host_() { return static_cast<Host*>(this); }
};

} // namespace esphome::ratgdo::dry_contact

#endif // PROTOCOL_DRYCONTACT
