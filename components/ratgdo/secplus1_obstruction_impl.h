#pragma once

// Secplus1Door's obstruction sources: the beam pin and the opener's answer to the wall panel's 0x39
// poll, shown together. These definitions are compiled once, with DoorControl's, by ratgdo.cpp, which
// defines RATGDO_SECPLUS1_OBSTRUCTION_IMPL (the guard keeps them out of ESPHome's main.cpp).
// Door is the RATGDOComponent the readings belong to (the tests' FakeHost), reached as Secplus1Door
// is its friend. It keeps obstruction_opener_ms_ and the obstruction_pin and obstruction_opener flags_.

#ifdef RATGDO_SECPLUS1_OBSTRUCTION_IMPL

#include "secplus1_door.h"

namespace esphome::ratgdo::secplus1 {

template <typename Host>
template <typename Door>
void Secplus1Door<Host>::obstruction_checked(Door& door, uint32_t now)
{
    age_opener_obstruction_(door, now);
}

template <typename Host>
template <typename Door>
ObstructionState Secplus1Door<Host>::pin_obstruction_state(Door& door, bool obstructed)
{
    door.flags_.obstruction_pin = obstructed;
    return obstruction_shown_(door);
}

template <typename Host>
template <typename Door>
void Secplus1Door<Host>::opener_obstruction(Door& door, ObstructionState obstruction_state)
{
    door.flags_.obstruction_opener = obstruction_state == ObstructionState::OBSTRUCTED;
    door.obstruction_opener_ms_ = static_cast<uint16_t>(millis());
    if (!door.flags_.obstruction_sensor_detected) {
        door.received(obstruction_state);
    }
    publish_obstruction_sources_(door);
}

template <typename Host>
template <typename Door>
void Secplus1Door<Host>::age_opener_obstruction_(Door& door, uint32_t now)
{
    // 16 bits wrap after 65 s; checked every OBSTRUCTION_CHECK_PERIOD, long before
    if (door.flags_.obstruction_opener && static_cast<uint16_t>(now - door.obstruction_opener_ms_) >= OPENER_FRESH_MS) {
        door.flags_.obstruction_opener = false;
        publish_obstruction_sources_(door);
    }
}

template <typename Host>
template <typename Door>
void Secplus1Door<Host>::drop_opener_obstruction(Door& door)
{
    if (door.flags_.obstruction_opener) {
        door.flags_.obstruction_opener = false;
        publish_obstruction_sources_(door);
    }
}

// The wait behind a STOP restarts rather than moving back by the slot (the scheduler gives no time
// left, and a deadline would cost RAM): it ends DOOR_STATE_CALLBACK_TIMEOUT after the last byte the
// queue put in a poll's place, which leaves time for two polls once the queue drains. Only a byte
// sent restarts it, and bytes come only from presses, so it outlasts that only while presses keep
// coming; the queue drains a few slots after they stop. A bare STOP keeps its first expiry, as in
// DoorControl::set_pending_()
template <typename Host>
template <typename Door>
void Secplus1Door<Host>::poll_slot_taken(Door& door)
{
    const DoorPending pending = door.door_pending_;
    if (pending != DoorPending::NONE && pending != DoorPending::STOP) {
        door.arm_pending_expiry_();
    }
    if (door.flags_.obstruction_opener) {
        door.obstruction_opener_ms_ = static_cast<uint16_t>(millis());
    }
}

template <typename Host>
template <typename Door>
ObstructionState Secplus1Door<Host>::obstruction_shown_(Door& door)
{
    // Read on its own: in one expression GCC loads the two flags as a word instead of a byte on ESP8266
    const bool pin = door.flags_.obstruction_pin;
    return pin || door.flags_.obstruction_opener ? ObstructionState::OBSTRUCTED : ObstructionState::CLEAR;
}

template <typename Host>
template <typename Door>
void Secplus1Door<Host>::publish_obstruction_sources_(Door& door)
{
    if (door.flags_.obstruction_sensor_detected) {
        door.obstruction_state = obstruction_shown_(door);
    }
}

} // namespace esphome::ratgdo::secplus1

#endif // RATGDO_SECPLUS1_OBSTRUCTION_IMPL
