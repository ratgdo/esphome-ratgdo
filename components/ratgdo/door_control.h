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
//   OPEN      door_open() once the door is at rest (Open while a STOP is on its way)
//   CLOSE     door_close() once the door is at rest (Close while closing behind a STOP or a
//             position move), with its TOGGLE fallback when no obstruction sensor is detected
//   CLOSE_AFTER_STOP  Close while opening: at STOPPED the action a Close from STOPPED sends (an
//             explicit CLOSE on dry contact encoder builds), door_close() if the door opened
//             all the way instead
//   POSITION  move to door_pending_position_ once the door is at rest
//   RETRY_OPEN, RETRY_CLOSE  a wrong-direction correction: the plain action, sent once, with no
//             intent so a second wrong-way start is not corrected again
// Any other command replaces it. A STOP that the door never answers expires; on dry contact
// encoder builds the others wait for the stopped watchdog, which always ends a move.
enum class DoorPending : uint8_t {
    NONE,
    STOP,
    OPEN,
    CLOSE,
    POSITION,
    CLOSE_AFTER_STOP,
    RETRY_OPEN,
    RETRY_CLOSE,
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
    // A door command the protocol dropped before it went out: what was timed from it is called off
    void door_command_dropped();
    // A door command the protocol replaced with a newer one before it went out
    void door_command_replaced();
    // toggle_closes: a TOGGLE sent for a Close (see close_action_())
    void door_action(DoorAction action, bool toggle_closes = false);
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
    // from: the state before this one, UNKNOWN when it was the same
    void door_at_rest_(DoorState door_state, DoorState from = DoorState::UNKNOWN);
    void stop_then_(DoorPending next);
    void keep_moving_(DoorPending next);
    void query_status_unless_at_(DoorState end, float after_s);
    void send_action_(DoorAction action, bool toggle_closes);
    DoorAction close_action_();
#ifdef RATGDO_USE_CLOSING_DELAY
    bool cancel_delayed_action_();
#else
    bool cancel_delayed_action_() { return false; } // nothing is ever held back
#endif
#if defined(PROTOCOL_DRYCONTACT) && !defined(RATGDO_USE_ENCODER)
    DoorState state_after_press_(DoorAction action);
    bool press_reverses_(DoorAction action);
    void warn_if_press_reverses_(DoorAction action);
#endif
    bool moving_(DoorState state);
    DoorState effective_state_();
#ifdef RATGDO_USE_ENCODER
    uint32_t encoder_stopped_ms_();
#endif

    Host* host_() { return static_cast<Host*>(this); }
};

} // namespace esphome::ratgdo
