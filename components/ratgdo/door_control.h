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

// Whether the hosts keep the last press sent (door_press_), still declared under PROTOCOL_SECPLUSV2.
// DoorControl's press tracking (door_press_sent(), the real press_unanswered_()) is built from the
// protocol's TRACKS_PRESS_ANSWERS and uses door_press_, so the protocol contract (door_protocol.h)
// ties TRACKS_PRESS_ANSWERS to this
#ifdef PROTOCOL_SECPLUSV2
inline constexpr bool DOOR_CONTROL_TRACKS_PRESSES = true;
#else
inline constexpr bool DOOR_CONTROL_TRACKS_PRESSES = false;
#endif

// Whether the hosts keep flags_.closed_mark (ratgdo.h, the tests' harness): it still follows
// PROTOCOL_SECPLUSV2 there, and the protocol contract (door_protocol.h) ties CLOSED_MARK to it
#ifdef PROTOCOL_SECPLUSV2
inline constexpr bool DOOR_CONTROL_CLOSED_MARK = true;
#else
inline constexpr bool DOOR_CONTROL_CLOSED_MARK = false;
#endif

// Whether the board has a door encoder (RATGDO_USE_ENCODER, set by codegen), for the code and the
// protocol hooks that depend on it
#ifdef RATGDO_USE_ENCODER
inline constexpr bool ENCODER_FITTED = true;
#else
inline constexpr bool ENCODER_FITTED = false;
#endif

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

// Whether the door was seen leaving CLOSED, where the protocol keeps the mark (CLOSED_MARK,
// Security+ 2.0). An opener stopped at the closed limit
// before its motor started reports STOPPED there, and opens on a CLOSE in that state
enum class ClosedMark : uint8_t {
    LEFT, // seen leaving CLOSED, or not known to be there
    CLOSED_REPORTED, // the opener reported CLOSED (or the cover restored 0), not left since
    STOPPED_SHOWN_CLOSED, // as CLOSED_REPORTED, and the CLOSED shown is the opener's STOPPED
};

// The last door press sent, until a report answers it (Security+ 2.0, door_press_sent())
struct DoorPressSent {
    uint32_t ms; // when it went out
    DoorState before; // the reported door state then
    DoorState direction; // where it sends the door (press_direction_())
    bool unanswered; // no report has shown its effect yet
};
static_assert(sizeof(DoorPressSent) == 8, "a 32-bit stamp, three bytes and padding");

// The door command and encoder handling of RATGDOComponent, split out so unit tests can build it
// against a fake host instead of ESPHome. Host is the class that derives from this one (CRTP), so
// the calls into it are resolved at compile time: RATGDOComponent on the device. The state still
// lives in Host. The definitions are in door_control_impl.h, compiled once in ratgdo.cpp.
template <typename Host>
class DoorControl {
protected:
    // The protocol's class, for its DoorControl hooks (the "DoorControl hooks" in Secplus1Door,
    // Secplus2Door and DryContactDoor). Host is not complete here: the type is looked up where a
    // definition or a member's requires-clause uses it, so its constants select code with if
    // constexpr, and members with requires(...), which exist only for the protocols that meet it
    template <typename H = Host>
    using protocol_t = decltype(H::protocol_);

public:
    // A door state from the opener, or (from_opener false) one the encoder count shows
    void received(const DoorState door_state, bool from_opener = true);
    void set_resolved_door_state(const DoorState door_state);
    // The cover's saved position at boot. At 0 the door is taken as not seen leaving CLOSED: an
    // opener stopped at the limit before the restart answers STOPPED there
    void door_position_restored(float position)
    {
        this->host_()->door_position = position;
        // An encoder board takes the mark from its saved calibration (encoder_calibration_loaded())
        if constexpr (protocol_t<>::CLOSED_MARK && !ENCODER_FITTED) {
            this->host_()->flags_.closed_mark = position == 0.0f ? ClosedMark::CLOSED_REPORTED : ClosedMark::LEFT;
        }
    }

    // An obstruction state the opener reported: shown only until the beam pin is detected
    void received(const ObstructionState obstruction_state);
    // A beam pin reading; a clear one (pulses) shows the sensor is wired
    void pin_obstruction(bool obstructed);
    // One obstruction check from obstruction_loop() at now: beam_break is dry contact's rate check,
    // line_high reads the line when no pulse came. Returns whether the sensor read asleep
    template <typename ReadLine>
    bool obstruction_check(bool beam_break, uint32_t pulses, bool awake, uint32_t now, ReadLine&& line_high)
    {
#ifdef PROTOCOL_SECPLUSV1
        this->age_opener_obstruction_(now);
#endif
        bool asleep = false;
        if (beam_break) {
            this->pin_obstruction(true);
        } else if (pulses > OBSTRUCTION_PULSES_LOWER_LIMIT) {
            this->pin_obstruction(false);
        } else if (pulses == 0) {
            // no pulses: the line is steady, low while asleep, high while obstructed (once the
            // sensor has been awake ASLEEP_SETTLE_MS)
            if (!line_high()) {
                asleep = true;
            } else if (awake) {
                this->pin_obstruction(true);
            }
        }
        return asleep;
    }
#ifdef PROTOCOL_SECPLUSV1
    // How long the opener's OBSTRUCTED answer counts once its polls stop: polls come every 750 ms,
    // and a queued byte holding one off renews it (poll_slot_taken())
    static constexpr uint16_t OPENER_FRESH_MS = 2000;
    // The opener's answer to the wall panel's 0x39 poll, asked every poll cycle. Security+ 1.0
    // shows OBSTRUCTED when the beam pin or the opener's fresh answer says so, CLEAR when both clear
    void opener_obstruction(const ObstructionState obstruction_state);
    // The polls that renew the opener's answer stopped (a sync, or a 0x37 panel took over): forget it
    void drop_opener_obstruction();
    // The emulated panel sent a queued byte in a poll's place, so the polls come a slot later: what
    // waits behind a STOP waits from this slot for the polls that confirm its answer, and the
    // opener's 0x39 answer stays fresh until its poll goes out
    void poll_slot_taken();
#endif

    void door_toggle();
    void door_open();
    void door_close();
    void door_stop();
#if defined(PROTOCOL_SECPLUSV2) || defined(PROTOCOL_DRYCONTACT)
    // The protocol removed a door command before it went out
    void door_command_removed(DoorAction removed);
#ifdef PROTOCOL_DRYCONTACT
    // A press went out, at once or once the one before it released: what it does to the door is
    // recorded and its timers start now, so one called off unsent leaves nothing to undo
    void door_press_out(DoorAction action);
#endif
#endif
    void door_action(DoorAction action);
    void door_move_to_position(float position);
    // The press tracking a protocol with TRACKS_PRESS_ANSWERS (Security+ 2.0) drives:
    // The door press about to go out: a Close becomes its TOGGLE fallback without obstruction
    // sensors, or UNKNOWN (dropped) where it would open or stop the door
    DoorAction door_press_due(DoorAction action)
        requires(protocol_t<>::TRACKS_PRESS_ANSWERS);
    // A door press the protocol transmitted, as door_press_due() was given it
    void door_press_sent(DoorAction action, uint32_t now)
        requires(protocol_t<>::TRACKS_PRESS_ANSWERS);
    // The door state, an unanswered press counting ahead of the report (an Open that went out reads OPENING)
    DoorState effective_door_state()
        requires(protocol_t<>::TRACKS_PRESS_ANSWERS)
    {
        return this->effective_state_();
    }
    // DoorControl holds a door command back: waiting for an earlier press's answer or the door to stop
    bool door_command_pending()
        requires(protocol_t<>::TRACKS_PRESS_ANSWERS)
    {
        return this->host_()->door_pending_ != DoorPending::NONE;
    }

#ifdef RATGDO_USE_ENCODER
    void encoder_received(const DoorState door_state);
    void reset_encoder_calibration();
    void on_encoder_update(int16_t raw);
    void check_encoder_stopped();
    void recalculate_encoder_state();
    void encoder_apply_state(int16_t raw);
    // The saved calibration (RATGDOEncoderSettings), loaded at boot. On Security+ 2.0, with both
    // ends and the direction known, a STOPPED at the closed end is shown CLOSED, as after a CLOSED,
    // since an opener stopped at the limit before the restart answers so
    void encoder_calibration_loaded(int16_t min, int16_t max, int16_t last, uint8_t min_calibrated, uint8_t max_calibrated);
    // RATGDOEncoderSettings::min_calibrated: bit 0 the end, bits 1 and 2 the direction Security+ 2.0
    // learned (dry contact boards restore theirs from the Encoder Reverse switch). A calibration
    // saved before had 0 or 1 there: the direction unknown
    static constexpr uint8_t ENC_SAVED_CALIBRATED = 1 << 0;
    static constexpr uint8_t ENC_SAVED_DIRECTION_KNOWN = 1 << 1;
    static constexpr uint8_t ENC_SAVED_REVERSE = 1 << 2;
#endif

protected:
#ifdef PROTOCOL_SECPLUSV1
    // On every obstruction check, a pin reading or not: the opener's answer ages out
    void age_opener_obstruction_(uint32_t now);
    // What the beam pin and the opener's answer say together
    ObstructionState obstruction_shown_()
    {
        return this->host_()->flags_.obstruction_pin || this->host_()->flags_.obstruction_opener ? ObstructionState::OBSTRUCTED : ObstructionState::CLEAR;
    }
    // Once the pin is detected, show obstruction_shown_()
    void publish_obstruction_sources_();
#endif
    void set_pending_(DoorPending pending);
    void clear_pending_();
    // The door came to rest at door_state: runs what waited behind the STOP
    void door_at_rest_(DoorState door_state);
    void arm_pending_expiry_();
    void door_sent_(DoorAction action);
    void stop_then_(DoorPending next);
    void keep_moving_(DoorPending next);
    // What supersede_unsent_() returns for a close or toggle the closing delay held back, which it
    // does not keep: never a STOP, so correction_goes_way_() does not take it for one
    static constexpr DoorAction HELD_BACK_CALLED_OFF = DoorAction::CLOSE;
    DoorAction supersede_unsent_();
    // A press that sends nothing: the protocol drops what an earlier press left under way
    void sends_nothing_() { this->host_()->protocol_.door_press_skipped(); }
    void query_status_unless_at_(DoorState end, float after_s);
    // Calls off query_status_unless_at_()'s read
    void cancel_status_read_();
    // Security+ 2.0 encoder boards: read the status after an end the encoder shows that the opener
    // did not report, unless a report comes first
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
    bool start_multi_press_(DoorAction command, DoorAction press);
    void cancel_rerun_();
    void warn_press_reverses_move_(float position);
#else
    void cancel_rerun_() { }
#endif
    bool moving_(DoorState state);
    float move_ms_(float delta);
    static bool at_rest_(DoorState state) { return state == DoorState::OPEN || state == DoorState::CLOSED || state == DoorState::STOPPED; }
    DoorState effective_state_();
    // Settle the position estimate where the door is now, and run it on no further
    inline void freeze_estimate_() __attribute__((always_inline))
    {
        this->host_()->door_position_update();
        this->host_()->cancel_position_sync_callbacks();
    }
#ifdef RATGDO_USE_ENCODER
    void mark_stop_commanded_(DoorAction action);
#if ENC_DIRECTION_CORRECTION_ENABLED
    bool correction_goes_way_(DoorPending next, DoorAction cancelled);
#endif
    bool encoder_calibrated_() { return this->host_()->flags_.enc_min_cal && this->host_()->flags_.enc_max_cal && this->host_()->enc_max_ != this->host_()->enc_min_; }
    void encoder_save_();
    void learn_end_(bool decreasing);
#endif
#if defined(PROTOCOL_SECPLUSV2) && defined(RATGDO_USE_ENCODER)
    // The calibrated count is more than a step from the closed end (encoder_apply_state()'s tolerance);
    // false while the direction is not known, which end is closed being a guess
    bool encoder_off_the_bottom_();
#else
    bool encoder_off_the_bottom_() { return false; }
#endif
    bool press_unanswered_()
        requires(protocol_t<>::TRACKS_PRESS_ANSWERS);
    // The helpers below have few callers and are inlined into them: a function costs more flash
    // Where a press sends a door headed `from`; UNKNOWN for a Toggle that can go either way
    [[gnu::always_inline]] inline DoorState press_direction_(DoorAction action, DoorState from)
        requires(protocol_t<>::TRACKS_PRESS_ANSWERS);
    // Whether a state the opener reported answers the last press
    [[gnu::always_inline]] inline void press_answered_(DoorState door_state)
        requires(protocol_t<>::TRACKS_PRESS_ANSWERS);
    // Only a protocol that tracks press answers has one unanswered; the others act on the reported state
    bool press_unanswered_()
        requires(!protocol_t<>::TRACKS_PRESS_ANSWERS)
    {
        return false;
    }
    void press_answered_(DoorState)
        requires(!protocol_t<>::TRACKS_PRESS_ANSWERS)
    {
    }
#ifdef RATGDO_USE_ENCODER
    uint32_t encoder_stopped_ms_();
#endif

    Host* host_() { return static_cast<Host*>(this); }
};

} // namespace esphome::ratgdo
