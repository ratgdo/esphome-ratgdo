#pragma once

#ifdef PROTOCOL_DRYCONTACT

#include "door_protocol.h"
#include "esphome/core/helpers.h"
#include "ratgdo_state.h"

#ifndef ENC_DIRECTION_CORRECTION_ENABLED
#define ENC_DIRECTION_CORRECTION_ENABLED 1 // Set to 0 to disable the wrong-direction stop-and-retry logic
#endif

namespace esphome::ratgdo::dry_contact {

// How long door_action() holds an output: a press of the single button, or of the open or close input
static constexpr uint32_t PRESS_MS = 500;
// How long the outputs stay released after a press before the next one: an opener counts a rise as
// a new press only after the line has been low a while (a Genie CM7600IC missed one after 50 ms,
// and counted it after 100 ms)
static constexpr uint32_t PRESS_RELEASE_MS = 100;
// A press due while the door closes, with an obstruction sensor fitted, waits this much longer: a
// beam break just before it is read by obstruction_loop() up to two checks later (a check comes
// once more than OBSTRUCTION_CHECK_PERIOD has passed, up to a loop late, and the check under way
// at the break can still read clear). One read but not yet as long as REVERSAL_BREAK_MS makes the
// press wait this long once more: the opener's reversal is counted by then and calls it off
static constexpr uint32_t OBSTRUCTION_READ_MS = 150;
// How long the wall button must read the same before it is reported: its contacts bounce
static constexpr uint32_t WALL_BUTTON_DEBOUNCE_MS = 50;
static_assert(WALL_BUTTON_DEBOUNCE_MS < (1u << 16), "the wall button's read time is kept in 16 bits");

// The limit switch and door action handling of DryContact, split out so unit tests can build it
// against a fake host instead of ESPHome, as DoorControl is for RATGDOComponent. Host is the class
// that derives from this one (CRTP): DryContact on the device. The definitions are in
// dry_contact_door_impl.h, compiled once in dry_contact.cpp. The limit and door state still lives
// in Host; the obstruction rate learned by beam_break() lives here.
template <typename Host>
class DryContactDoor {
public:
    // Presses the outputs for action; while a press is held or just released, the action waits
    // and goes out as a press of its own once the line has been low PRESS_RELEASE_MS. The last
    // action to wait is the one sent
    void door_action(DoorAction action);
    // The action waiting for the press before it. An Open or Close waiting to run again
    // (start_multi_press_()) goes too, and is not returned: its first press went out
    DoorAction cancel_queued_door_commands();
    void set_open_limit(bool state) { this->set_limit_(true, state); }
    void set_close_limit(bool state) { this->set_limit_(false, state); }
    void send_door_state();
    // Each loop: reads the wall button on the control line and reports it once debounced; a press
    // changes the door state as a press of its single button (wall_button_pressed_()) and sends nothing
    void read_wall_button(uint32_t now);
    // Against the learned pulse rate, see dry_contact_door_impl.h
    bool beam_break(uint32_t pulses, uint32_t elapsed_ms, bool awake);
    // With discrete_controls; a stopped opener answers the single button by reversing its last move.
    // The board's discrete outputs are configured either way, so a pin alone does not say
    bool has_output_for(DoorAction action)
    {
        return this->host_()->discrete_controls_
            && ((action == DoorAction::OPEN && this->host_()->discrete_open_pin_ != nullptr)
                || (action == DoorAction::CLOSE && this->host_()->discrete_close_pin_ != nullptr));
    }

    // DoorControl hooks. DoorProtocolContract (door_protocol.h) says what each one asks; the comments
    // here say why this protocol's answer differs
    // Nothing is left under way to drop
    void door_press_skipped() { }
    // The opener cannot count another press while the wall button holds its control line: the
    // person at the wall wins, and a door command is ignored
    static constexpr bool BLOCKS_DOOR_COMMANDS = true;
    template <typename Door>
    static bool door_command_blocked(Door& door) { return *door.button_state == ButtonState::PRESSED; }
    // With a close output
    bool closes_without_sensors() { return this->has_output_for(DoorAction::CLOSE); }
    static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
    // In door_press_out(): a press can wait for the one before it
    static constexpr bool REPORTS_PRESS_SENT = true;
    static constexpr bool STOP_WAIT_FROM_SEND = false;
    // The STOP pulse has settled by then
    static constexpr uint32_t STOP_ANSWER_WAIT_MS = 2000;
    // With an encoder there are no limit switches: its count is the only door state source
    static constexpr bool ENCODER_IS_ONLY_DOOR_SOURCE = ENCODER_FITTED;
    // ... and its stopped watchdog reports a stop mid-travel. Limit switches report only the ends
    static constexpr bool REPORTS_STOPS = ENCODER_FITTED;
    // No press is matched to the report that answers it
    template <typename Door>
    static constexpr bool press_unanswered(Door&) { return false; }
    template <typename Door>
    static DoorState door_state_ahead(Door& door)
    {
        if constexpr (!ENCODER_FITTED) {
            return motion_(door); // the way a press sends it, before its limit switch shows that
        }
        return *door.door_state;
    }
    // The closed limit or the encoder shows CLOSED: nothing to correct
    template <typename Door>
    static DoorState door_state_received(Door&, DoorState reported, bool) { return reported; }
    template <typename Door>
    static void restored_at_boot(Door&, bool) { }
    template <typename Door>
    static void encoder_step(Door&, int16_t) { }
    // Nothing to read back after an end only the encoder shows
    template <typename Door>
    static void encoder_end_inferred(Door&, DoorState) { }
    // Without an encoder nothing shows what a press does, so the press is planned from the last
    // state (definitions in dry_contact_presses_impl.h, compiled with DoorControl's by door_control.cpp)
    template <typename Door>
    static inline bool ESPHOME_ALWAYS_INLINE multi_press(Door& door, DoorAction command, DoorAction press)
    {
        if constexpr (ENCODER_FITTED) {
            return false; // the encoder sees where a press sends the door
        } else {
            return start_multi_press_(door, command, press);
        }
    }
    // One button reverses a door stopped mid-travel
    template <typename Door>
    static inline bool ESPHOME_ALWAYS_INLINE move_press_reverses(Door& door, float delta, float position)
    {
        if constexpr (!ENCODER_FITTED) {
            if (press_reverses_(door, delta > 0 ? DoorAction::OPEN : DoorAction::CLOSE)) {
                warn_press_reverses_move_(door, position);
                return true;
            }
        }
        return false;
    }
    // The one button has no other press to try
    template <typename Door>
    static constexpr bool turn_after_unanswered_stop(Door&, DoorPending) { return false; }
    // For a STOP that went out at once: door_press_out() drops what waits behind one sent later
    template <typename Door>
    static inline bool ESPHOME_ALWAYS_INLINE stop_press_reversed(Door& door, DoorState before, DoorPending next)
    {
        if constexpr (!ENCODER_FITTED) {
            if (*door.door_state != before) {
                if (next == DoorPending::POSITION) {
                    warn_press_reverses_move_(door, door.door_pending_position_);
                }
                return true;
            }
        }
        return false;
    }
    // The STOP that ends a move to a position (next STOP) would start a door still at an end: the opener
    // missed the press, or reversed the door before its limit switch released.
    // With the beam blocked, a STOP of ratgdo's own goes only to a door that reads CLOSING: one that
    // opens is left to open, also when the opener is only assumed to have reversed it
    template <typename Door>
    static bool own_stop_ruled_out(Door& door, DoorPending next)
    {
        return (next == DoorPending::STOP && at_end_(door)) || press_ruled_out_(door, DoorAction::STOP, true);
    }
    // Kept for the correction below
    template <typename Door>
    static inline void ESPHOME_ALWAYS_INLINE direction_intended(Door& door, int8_t dir)
    {
        if constexpr (ENCODER_FITTED) {
            door.encoder_.intend(dir);
        }
    }
    static constexpr bool CORRECTS_DIRECTION = ENCODER_FITTED && ENC_DIRECTION_CORRECTION_ENABLED;
    // The wrong-direction correction: with one button the opener picks the way, so a door that goes
    // the other way from the command is stopped and the command sent again
    template <typename Door>
    static inline void ESPHOME_ALWAYS_INLINE correction_dir_set(Door& door, DoorPending next);
    template <typename Door>
    static bool correction_goes_way(Door& door, DoorPending next, DoorAction cancelled);
    template <typename Door>
    static inline void ESPHOME_ALWAYS_INLINE correction_called_off(Door& door);
    template <typename Door>
    static inline void ESPHOME_ALWAYS_INLINE correct_direction(Door& door, DoorState in_motion);
    // With an encoder, a plain CLOSE: the same button pulse as a toggle
    template <typename Door>
    static inline bool ESPHOME_ALWAYS_INLINE close_after_stop(Door& door);
    // A Toggle behind a STOP is a press of its own here
    template <typename Door>
    static inline bool ESPHOME_ALWAYS_INLINE toggle_pending(Door& door);
    // Without an encoder, the direction the door stopped from: the next press reverses it
    // (state_after_press_())
    template <typename Door>
    static inline void ESPHOME_ALWAYS_INLINE door_state_changing(Door& door, DoorState state, uint32_t)
    {
        if constexpr (!ENCODER_FITTED) {
            const DoorState from = *door.door_state;
            door.protocol_.leaving_ = false;
            if (state == DoorState::STOPPED && state_moving(from)) {
                door.protocol_.stopped_from_ = from;
            }
        }
    }
    // The pin is the only source: shown as it is, and none ages out. A sensor that trips while the door
    // closes makes the opener reverse it
    template <typename Door>
    static void obstruction_checked(Door&, uint32_t) { }
    template <typename Door>
    static ObstructionState pin_obstruction_state(Door& door, bool obstructed);
    // A press went out, at once or once the one before it released: what it does to the door is
    // recorded and its timers start now, so one called off unsent leaves nothing to undo
    template <typename Door>
    static void door_press_out(Door& door, DoorAction action);

protected:
    // Where a pulse sends the door, and whether it reverses a door stopped mid-travel
    template <typename Door>
    static DoorState state_after_press_(Door& door, DoorAction action);
    template <typename Door>
    static bool press_reverses_(Door& door, DoorAction action);
    template <typename Door>
    static bool start_multi_press_(Door& door, DoorAction command, DoorAction press);
    template <typename Door>
    static void warn_press_reverses_move_(Door& door, float position);
    // The door state, or the way the door has started to go before the state shows it: counted by an
    // encoder, or without one taken from a press at an end (leaving_)
    template <typename Door>
    static DoorState motion_(Door& door);
    // A press sent the door off, away from an end it still shows or back to it: within LEAVING_MS its limit
    // switch shows that
    template <typename Door>
    static void await_limit_(Door& door);
    // Whether the door shows an end, and an encoder has not seen it start from there
    template <typename Door>
    static bool at_end_(Door& door);
    // Whether the blocked beam rules out the press about to go out: any that could close the door, and
    // a STOP the user did not ask for (own_stop, or a command waits behind it) unless the door closes
    template <typename Door>
    static bool press_ruled_out_(Door& door, DoorAction action, bool own_stop = false);
    // The opener reversed the closing door for an obstruction
    template <typename Door>
    static void opener_reversed_(Door& door);
    // A wall button press: calls off what ratgdo had planned (call_off_planned_()), and changes the
    // door as a press of its single button
    template <typename Door>
    static void wall_button_pressed_(Door& door);
    // Whether the door closes, as far as an obstruction goes: with an encoder, also once it has
    // counted the opener's reversal as a wrong-way start and the correction of the close waits;
    // without one, no longer once a press that stops it has gone out (door_press_out() froze the
    // estimate), though it reads CLOSING until that settles: the press also halts a reversal
    template <typename Door>
    static bool closing_(Door& door)
    {
        const DoorState state = *door.door_state;
        if constexpr (ENCODER_FITTED) {
            return state == DoorState::CLOSING || door.door_pending_ == DoorPending::RETRY_CLOSE;
        }
        return state == DoorState::CLOSING && door.door_start_moving != 0;
    }
    // Runs what is due now; while the door closes with an obstruction sensor fitted, on TIMER after
    // OBSTRUCTION_READ_MS, once obstruction_loop() has read a beam break from just before now, so the
    // opener's reversal can call it off (opener_reversed_()). run captures nothing, so the callback
    // stays within the scheduler's inline storage
    template <uint32_t TIMER, typename Door, typename Run>
    static void after_obstruction_read_(Door& door, DoorAction command, Run run)
    {
        if (door.flags_.obstruction_sensor_detected && closing_(door)) {
            wait_for_obstruction_read_<TIMER, Run>(door, command, true);
        } else {
            run(door, command);
        }
    }
    // With again, waits once more if the beam is blocked but not long enough to count: the next check
    // or two reads it clear or counts it. Only once, so a flickering beam cannot hold a Stop back
    template <uint32_t TIMER, typename Run, typename Door>
    static void wait_for_obstruction_read_(Door& door, DoorAction command, bool again)
    {
        door.set_timeout(TIMER, OBSTRUCTION_READ_MS, [&door, command, again] {
            const uint8_t blocked_ms = door.protocol_.blocked_ms_;
            if (again && blocked_ms != 0 && blocked_ms < REVERSAL_BREAK_MS) {
                wait_for_obstruction_read_<TIMER, Run>(door, command, false);
            } else {
                Run { }(door, command);
            }
        });
    }
    // How long a door counts as moving after a press at an end: its limit switch is filtered for 500 ms
    // and releases only once the door has moved off it. If the opener missed the press, no repeat of it
    // is sent until then
    static constexpr uint32_t LEAVING_MS = 2000;
    static constexpr float BEAM_BREAK_MARGIN = 3; // pulses per check below the learned rate
    static constexpr uint8_t PULSE_AVERAGE_CHECKS = 40; // checks per block average, about 2 s
    // Beam break checks, about 1 s of them, after which the sensor is taken to pulse slower
    static constexpr uint8_t SLOWER_SENSOR_CHECKS = 20;
    // ...out of this many recent checks: a sensor whose rate sits on the threshold still counts
    // below it two checks in three, while one walking through the beam is gone within 20 checks
    static constexpr uint8_t SLOWER_SENSOR_WINDOW = 30;
    // The longest a reported beam break holds, see beam_break()
    static constexpr uint16_t HOLD_MS = 30000;
    // How long the beam must be missing while the door closes to count as the opener reversing it: a
    // shorter loss (a glitch) only shows as an obstruction. Someone walking through breaks it longer
    static constexpr uint8_t REVERSAL_BREAK_MS = 75;
    static constexpr uint8_t BREAK_COUNTED = 255; // blocked_ms_: that long was reached

    void clear_low_run_()
    {
        this->low_history_ = 0;
        this->low_sum_ = 0;
        this->low_checks_ = 0;
    }

    // Starts a new block average from avg
    void set_pulse_average_(float avg)
    {
        this->pulse_average_ = avg;
        this->pulse_sum_ = 0;
        this->pulse_checks_ = 0;
    }
    // Records one limit input (also on a sync reread) and whether the door was at that limit just
    // before, then reports the state
    void set_limit_(bool open, bool state);
    // A limit turned on (reached): the door is at rest there, and a Stop still waiting for the
    // press before it would start it again. A command behind it stays: it runs from the limit
    void drop_waiting_stop_(bool reached)
    {
        if (reached && this->waiting_ == DoorAction::STOP) {
            this->waiting_ = DoorAction::UNKNOWN;
            this->parent_()->stop_called_off_();
        }
    }
    // Drives action's outputs high, then releases them after PRESS_MS
    void press_(DoorAction action);
    // The line has been low PRESS_RELEASE_MS (and, closing with a press waiting, the obstruction
    // checks have covered it): the press waiting, if any, goes out
    void line_free_();
    // Drives action's outputs to level: the single button, and the open or close input if fitted
    void write_outputs_(DoorAction action, bool level);

    Host* host_() { return static_cast<Host*>(this); }
    // The RATGDOComponent the protocol reports to (RATGDOComponent itself in the tests' harness)
    auto* parent_() { return this->host_()->ratgdo_; }

    // Learned obstruction pulse rate, see beam_break()
    float pulse_average_ { 0 }; // pulses per check period, 0 until learned
    float pulse_sum_ { 0 };
    float low_sum_ { 0 }; // of the beam break checks since the latest run of them began
    uint32_t low_history_ { 0 }; // one bit per recent closing check, set for a beam break
    uint16_t low_checks_ { 0 };
    // How much longer a beam break reported while closing holds (opener_reversed_()); 0: none does
    uint16_t hold_left_ms_ { 0 };
    uint8_t pulse_checks_ { 0 };
    // How long the beam has been missing since the last clear check, going by the pulses missed
    uint8_t blocked_ms_ { 0 };
    // Bit fields, so blocked_ms_ above costs no RAM
    // The action whose press holds the outputs or has just released them (TIMEOUT_DRY_CONTACT_PRESS
    // pending); UNKNOWN once the line is free
    DoorAction pressed_ : 4 { DoorAction::UNKNOWN };
    // The action waiting for that press to end, UNKNOWN for none
    DoorAction waiting_ : 4 { DoorAction::UNKNOWN };
    // The door state the limits last showed, reported to the parent
    DoorState door_state_ { DoorState::UNKNOWN };
    // One limit switch input: reached, and whether the door was at that limit just before its
    // latest update
    struct Limit {
        uint8_t reached : 1;
        uint8_t last : 1;
    };
    struct {
        Limit open;
        Limit close;
    } limits_ { };
#ifndef RATGDO_USE_ENCODER
    // Bit fields, so hold_left_ms_ above costs no RAM
    // The direction a STOP ended: the next press reverses it
    DoorState stopped_from_ : 4 { DoorState::UNKNOWN };
    // A Stop, or any press, while closing reverses the door instead of stopping it. Default off; the
    // planned configuration switch makes it settable
    bool stop_reverses_while_closing_ : 1 { false };
    // A press sent the door away from the end it still shows, less than LEAVING_MS ago
    bool leaving_ : 1 { false };
#endif
};

} // namespace esphome::ratgdo::dry_contact

#endif // PROTOCOL_DRYCONTACT
