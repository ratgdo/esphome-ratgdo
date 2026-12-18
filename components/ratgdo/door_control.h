#pragma once

#ifndef ENC_DIRECTION_CORRECTION_ENABLED
#if defined(PROTOCOL_DRYCONTACT)
#define ENC_DIRECTION_CORRECTION_ENABLED 1 // Set to 0 to disable the wrong-direction stop-and-retry logic
#else
#define ENC_DIRECTION_CORRECTION_ENABLED 0
#endif
#endif

#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::ratgdo {

// What DoorControl waits for after it sent a STOP. A STOP is only answered when the door reports
// its next state (on encoder builds, when the stopped watchdog fires); until then:
//   STOP      another Stop is dropped: on single-button openers a second pulse restarts the door
//   OPEN      send OPEN once the door is at rest (a wrong-direction correction)
//   CLOSE     send CLOSE once the door is at rest (Close while opening, or a correction)
//   POSITION  move to door_pending_position_ once the door is at rest
// Any other command replaces it. A STOP that the door never answers expires; on dry contact
// encoder builds the others wait for the stopped watchdog, which always ends a move.
enum class DoorPending : uint8_t {
    NONE,
    STOP,
    OPEN,
    CLOSE,
    POSITION,
};

// The door command and encoder handling of RATGDOComponent, split out so unit tests can build it
// against a fake host instead of ESPHome. Host is the class that derives from this one (CRTP), so
// the calls into it are resolved at compile time: RATGDOComponent on the device. The state still
// lives in Host. The definitions are in door_control_impl.h, compiled once in ratgdo.cpp.
template <typename Host>
class DoorControl {
public:
    void received(const DoorState door_state);
    void set_resolved_door_state(const DoorState door_state);

    void door_toggle();
    void door_open();
    void door_close();
    void door_stop();
    void door_action(DoorAction action);
    void door_move_to_position(float position);

#ifdef RATGDO_USE_ENCODER
    void encoder_received(const DoorState door_state);
    void reset_encoder_calibration();
    void on_encoder_update(int16_t raw);
    void check_encoder_stopped();
    void recalculate_encoder_state();
    void encoder_apply_state(int16_t raw);
#endif

protected:
    void set_pending_(DoorPending pending);
    void clear_pending_();
    void door_at_rest_(DoorState door_state);
    void stop_then_(DoorPending next);
    void keep_moving_(DoorPending next);
#ifdef RATGDO_USE_ENCODER
    uint32_t encoder_stopped_ms_();
#endif

    Host* host_() { return static_cast<Host*>(this); }
};

} // namespace esphome::ratgdo
