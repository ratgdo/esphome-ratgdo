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

// Security+ 2.0: whether the door was seen leaving CLOSED. An opener stopped at the closed limit
// before its motor started reports STOPPED there, and opens fully on a CLOSE in that state
enum class ClosedMark : uint8_t {
    LEFT, // seen leaving CLOSED, or not known to be there
    CLOSED_REPORTED, // the opener reported CLOSED (or the cover restored 0), and nothing since showed it leave
    STOPPED_SHOWN_CLOSED, // as CLOSED_REPORTED, and the CLOSED shown is the opener's STOPPED
};

// The last door press the protocol put on the wire, until a door report answers it. Security+ 2.0
// feeds it (door_press_sent())
struct DoorPressSent {
    uint32_t ms; // when it went out
    DoorState before; // the reported door state then
    DoorState direction; // where it sends the door, from where it was headed then (press_direction_())
    bool unanswered; // no report has shown its effect yet
};
static_assert(sizeof(DoorPressSent) == 8, "a 32-bit stamp, three bytes and padding");

// The door command and encoder handling of RATGDOComponent, split out so unit tests can build it
// against a fake host instead of ESPHome. Host is the class that derives from this one (CRTP), so
// the calls into it are resolved at compile time: RATGDOComponent on the device. The state still
// lives in Host. The definitions are in door_control_impl.h, compiled once in ratgdo.cpp.
template <typename Host>
class DoorControl {
public:
    // A door state from the opener, or (from_opener false) one the encoder count shows
    void received(const DoorState door_state, bool from_opener = true);
    void set_resolved_door_state(const DoorState door_state);
    // The cover's position saved before a restart. At 0 the door is taken as not seen leaving
    // CLOSED: an opener that stopped at the closed limit before the restart answers STOPPED
    // there, and its first report after boot is shown as CLOSED. Encoder boards get their state
    // from the encoder count instead
    void door_position_restored(float position)
    {
        this->host_()->door_position = position;
#if defined(PROTOCOL_SECPLUSV2) && !defined(RATGDO_USE_ENCODER)
        this->host_()->flags_.closed_mark = position == 0.0f ? ClosedMark::CLOSED_REPORTED : ClosedMark::LEFT;
#endif
    }

    void door_toggle();
    void door_open();
    void door_close();
    void door_stop();
#ifdef PROTOCOL_SECPLUSV2
    // The protocol removed a door command before it went out
    void door_command_removed(DoorAction removed);
#endif
    void door_action(DoorAction action);
    void door_move_to_position(float position);
#ifdef PROTOCOL_SECPLUSV2
    // The door press the protocol is about to send: a Close as its TOGGLE fallback when no
    // obstruction sensor is detected (not a move to a position's), and UNKNOWN (drop it) when that
    // TOGGLE would open a closed door or stop a closing one
    DoorAction door_press_due(DoorAction action);
    // A door press the protocol transmitted, as door_press_due() was given it; the expected
    // direction is DoorControl's from here
    void door_press_sent(DoorAction action, uint32_t now);
    // How long a press counts as in flight, from the last one sent: the opener answers a single
    // press in about 1.1 s, a press and a STOP behind it in up to 2.2 s
    static constexpr uint32_t PRESS_ANSWER_WAIT_MS = 2500;
    // How long what waits behind a STOP waits for the door to rest, from the STOP going out: past
    // its answer window, so a report deferred to the window's end still finds it
    static constexpr uint32_t STOP_ANSWER_WAIT_MS = PRESS_ANSWER_WAIT_MS + 500;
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
    // The door came to rest at door_state: runs what waited behind the STOP
    void door_at_rest_(DoorState door_state);
    void arm_pending_expiry_();
    void door_sent_(DoorAction action);
    void stop_then_(DoorPending next);
    void keep_moving_(DoorPending next);
    bool supersede_unsent_();
    // A press that sends nothing: a Security+ 1.0 toggle sequence still under way would move the
    // door later. A press that sends something keeps it until door_action() replaces it
    void sends_nothing_()
    {
#ifdef PROTOCOL_SECPLUSV1
        this->host_()->protocol_.drop_sequence();
#endif
    }
    void query_status_unless_at_(DoorState end, float after_s);
    // Calls off query_status_unless_at_()'s read
    void cancel_status_read_();
    // Security+ 2.0 encoder boards: an end the encoder shows that the opener did not report (manual
    // operation latched, a recalculation) has its status read CONFIRM_STATE_MS later, unless a
    // report comes first (received()). Not a STOPPED shown as CLOSED: the opener answers STOPPED
    // there until the next press
#if defined(PROTOCOL_SECPLUSV2) && defined(RATGDO_USE_ENCODER)
    void confirm_inferred_end_(DoorState state);
#else
    void confirm_inferred_end_(DoorState) { }
#endif
    void send_action_(DoorAction action);
    void send_close_();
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
    float move_ms_(float delta);
    static bool at_rest_(DoorState state) { return state == DoorState::OPEN || state == DoorState::CLOSED || state == DoorState::STOPPED; }
    DoorState effective_state_();
#ifdef RATGDO_USE_ENCODER
    void mark_stop_commanded_(DoorAction action);
#endif
#if defined(PROTOCOL_SECPLUSV2) && defined(RATGDO_USE_ENCODER)
    // The encoder count, calibrated at both ends, more than a step from the closed end (the
    // tolerance encoder_apply_state() shows CLOSED within): the door has left CLOSED
    bool encoder_off_the_bottom_();
#else
    bool encoder_off_the_bottom_() { return false; }
#endif
#ifdef PROTOCOL_SECPLUSV2
    bool press_unanswered_();
    // The helpers below have few callers and are inlined into them: a function costs more flash
    // Where a press sends the door headed `from`: the way it moves it, the end it is already at, or
    // STOPPED; UNKNOWN for a Toggle of a door moving or stopped, which goes either way
    inline DoorState press_direction_(DoorAction action, DoorState from) __attribute__((always_inline));
    // Whether a state the opener reported answers the last press
    inline void press_answered_(DoorState door_state) __attribute__((always_inline));
#else
    // Only Security+ 2.0 reports the presses it sends; the others act on the reported state
    bool press_unanswered_() { return false; }
    void press_answered_(DoorState) { }
#endif
#ifdef RATGDO_USE_ENCODER
    uint32_t encoder_stopped_ms_();
#endif

    Host* host_() { return static_cast<Host*>(this); }
};

} // namespace esphome::ratgdo
