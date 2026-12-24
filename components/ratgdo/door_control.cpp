// DoorControl, DoorEncoder and the protocols' code that DoorControl calls, compiled once for
// RATGDOComponent: each _impl.h is empty without the define ahead of it.

#include "common.h"
#include "ratgdo.h"
#include "ratgdo_state.h"

#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome::ratgdo {

ESPHOME_LOG_TAG(TAG, "ratgdo");

using namespace scheduler_ids;
}  // namespace esphome::ratgdo

#define RATGDO_DOOR_CONTROL_IMPL
#include "door_control_impl.h"
#define RATGDO_DOOR_ENCODER_IMPL
#include "door_encoder_impl.h"

namespace esphome::ratgdo {

template class DoorControl<RATGDOComponent>;
template class DoorEncoder<RATGDOComponent>;

}  // namespace esphome::ratgdo

// What both Security+ protocols share, compiled here with DoorControl, which calls it
// (secplus_door_impl.h)
#if defined(PROTOCOL_SECPLUSV1) || defined(PROTOCOL_SECPLUSV2)
#define RATGDO_SECPLUS_DOOR_IMPL
#include "secplus_door_impl.h"
#endif

// Secplus2Door's press tracking, compiled here with DoorControl, which it calls (secplus2_press_impl.h)
#ifdef PROTOCOL_SECPLUSV2
#define RATGDO_SECPLUS2_PRESS_IMPL
#include "secplus2_press_impl.h"

namespace esphome::ratgdo {
// secplus2.cpp calls these two (send_due_(), transmit_queued_()); every other press function is used
// only here, so only these need an explicit instantiation
template DoorAction secplus2::Secplus2Door<ProtocolImpl>::door_press_due(RATGDOComponent &, DoorAction);
template void secplus2::Secplus2Door<ProtocolImpl>::door_press_sent(RATGDOComponent &, DoorAction, uint32_t);
#ifdef RATGDO_USE_ENCODER
// Out of line: received() and on_encoder_update() both use it
template bool secplus2::Secplus2Door<ProtocolImpl>::encoder_off_the_bottom(RATGDOComponent &);
#endif
}  // namespace esphome::ratgdo
#endif

// DryContactDoor's presses, compiled here with DoorControl, which they call (dry_contact_presses_impl.h)
#ifdef PROTOCOL_DRYCONTACT
#define RATGDO_DRY_CONTACT_PRESSES_IMPL
#include "dry_contact_presses_impl.h"

namespace esphome::ratgdo {
// dry_contact.cpp calls door_press_out() and press_ruled_out() (door_action()) and
// wall_button_pressed() (read_wall_button()), so they need an explicit instantiation.
// warn_press_reverses_move() gets one too, so it stays out of line instead of inlined into each caller
template void dry_contact::DryContactDoor<ProtocolImpl>::door_press_out(RATGDOComponent &, DoorAction);
template bool dry_contact::DryContactDoor<ProtocolImpl>::press_ruled_out(RATGDOComponent &, DoorAction, bool);
template void dry_contact::DryContactDoor<ProtocolImpl>::wall_button_pressed(RATGDOComponent &);
#ifndef RATGDO_USE_ENCODER
template void dry_contact::DryContactDoor<ProtocolImpl>::warn_press_reverses_move(RATGDOComponent &, float);
#else
// Out of line, as when it was DoorControl's correction_goes_way_()
template bool dry_contact::DryContactDoor<ProtocolImpl>::correction_goes_way(RATGDOComponent &, DoorPending,
                                                                             DoorAction);
#endif
}  // namespace esphome::ratgdo
#endif

// Secplus1Door's obstruction sources, compiled here with DoorControl, which they call
// (secplus1_obstruction_impl.h)
#ifdef PROTOCOL_SECPLUSV1
#define RATGDO_SECPLUS1_OBSTRUCTION_IMPL
#include "secplus1_obstruction_impl.h"

namespace esphome::ratgdo {
// secplus1.cpp calls the first three; the others stay out of line, as when they were DoorControl's
template void secplus1::Secplus1Door<ProtocolImpl>::opener_obstruction(RATGDOComponent &, ObstructionState);
template void secplus1::Secplus1Door<ProtocolImpl>::drop_opener_obstruction(RATGDOComponent &);
template void secplus1::Secplus1Door<ProtocolImpl>::poll_slot_taken(RATGDOComponent &);
template ObstructionState secplus1::Secplus1Door<ProtocolImpl>::obstruction_shown(RATGDOComponent &);
template void secplus1::Secplus1Door<ProtocolImpl>::publish_obstruction_sources(RATGDOComponent &);
}  // namespace esphome::ratgdo
#endif
