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

// The last door press the protocol put on the wire, until a door report answers it. Security+ 2.0
// feeds it (door_press_sent()); Security+ 1.0 could later
struct DoorPressSent {
    uint32_t ms; // when it went out
    DoorState before; // the reported door state then
    DoorState direction; // which way it moves the door, from where it was headed then; UNKNOWN for a STOP
    // One byte: the struct is 8 bytes, not 12
    DoorAction action : 3;
    DoorIntent intent : 2;
    bool unanswered : 1;
    bool motor_on : 1; // a MOTOR_ON came since the last press that was not a STOP
};
static_assert(sizeof(DoorPressSent) == 8, "a 32-bit stamp and four bytes");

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
    // intent: which way it means to move the door; a TOGGLE sent for a Close (see close_action_())
    // is CLOSING. Without one, an OPEN is OPENING, a CLOSE CLOSING, and the rest UNKNOWN
    void door_action(DoorAction action, DoorIntent intent);
    void door_action(DoorAction action)
    {
        this->door_action(action,
            action == DoorAction::OPEN ? DoorIntent::OPENING : (action == DoorAction::CLOSE ? DoorIntent::CLOSING : DoorIntent::UNKNOWN));
    }
    void door_move_to_position(float position);
#ifdef PROTOCOL_SECPLUSV2
    // A door press the protocol transmitted; the expected direction is DoorControl's from here
    void door_press_sent(DoorAction action, DoorIntent intent);
    // A MOTOR_ON from the opener: the motor ran, so a STOPPED after it is not taken for CLOSED
    void door_motor_on() { this->host_()->door_press_.motor_on = true; }

    // How long a press counts as in flight, from the last one sent: the opener answers a single
    // press in about 1.1 s, a press and a STOP behind it in up to 2.2 s
    static constexpr uint32_t PRESS_ANSWER_WAIT_MS = 2500;
    // How long the same press, unanswered, counts as a repeat
    static constexpr uint32_t PRESS_REPEAT_MS = 1000;
#endif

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
    void door_at_rest_(DoorState door_state);
    void forget_unsent_move_();
    void stop_then_(DoorPending next);
    void keep_moving_(DoorPending next);
    void query_status_unless_at_(DoorState end, float after_s);
    void send_action_(DoorAction action, DoorIntent intent);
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
    void mark_stop_commanded_(DoorAction action);
#endif
#ifdef PROTOCOL_SECPLUSV2
    bool press_unanswered_();
    // The helpers below have one caller each and are inlined into it: a function costs more flash
    // How long a press unanswered stays so
    inline uint32_t press_wait_left_() __attribute__((always_inline));
    // A user's Toggle unanswered: it moves the door one way or the other
    inline bool toggle_unanswered_() __attribute__((always_inline));
    // Which way a press moves the door headed `from`; UNKNOWN for a STOP
    inline DoorState press_direction_(DoorAction action, DoorIntent intent, DoorState from) __attribute__((always_inline));
    // OPENING or CLOSING while a press is unanswered, else UNKNOWN
    inline DoorState press_in_flight_() __attribute__((always_inline));
    inline bool answers_press_(DoorState door_state) __attribute__((always_inline));
    // A reported door state: answers the last press, and resolves a STOPPED from a door that
    // never left the closed limit to CLOSED
    inline DoorState press_answered_(DoorState door_state) __attribute__((always_inline));
    inline bool repeats_sent_press_(DoorAction action, DoorIntent intent) __attribute__((always_inline));
#else
    // Only Security+ 2.0 reports the presses it sends; the others act on the reported state
    bool press_unanswered_() { return false; }
    uint32_t press_wait_left_() { return 0; }
    bool toggle_unanswered_() { return false; }
    DoorState press_in_flight_() { return DoorState::UNKNOWN; }
    DoorState press_answered_(DoorState door_state) { return door_state; }
    bool repeats_sent_press_(DoorAction, DoorIntent) { return false; }
#endif
#ifdef RATGDO_USE_ENCODER
    uint32_t encoder_stopped_ms_();
#endif

    Host* host_() { return static_cast<Host*>(this); }
};

} // namespace esphome::ratgdo
