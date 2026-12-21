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
    // DoorControl calls off the action waiting for the press before it, if any, and is told
    // (door_command_removed()) so it stops expecting it; returns the action called off
    DoorAction cancel_queued_door_commands();
    void set_open_limit(bool state) { this->set_limit_(true, state); }
    void set_close_limit(bool state) { this->set_limit_(false, state); }
    void send_door_state();
    // Whether an obstruction check (pulses counted over elapsed_ms; awake: the sensor has not read
    // asleep for the last ASLEEP_SETTLE_MS) is a brief beam break, see dry_contact_door_impl.h
    bool beam_break(uint32_t pulses, uint32_t elapsed_ms, bool awake);
    // Whether OPEN or CLOSE drives an opener input of its own (discrete_controls); otherwise it is
    // a press of the single button, which a stopped opener answers by reversing its last move.
    // The board's discrete outputs are configured either way, so a pin alone does not say
    bool has_output_for(DoorAction action)
    {
        return this->host_()->discrete_controls_
            && ((action == DoorAction::OPEN && this->host_()->discrete_open_pin_ != nullptr)
                || (action == DoorAction::CLOSE && this->host_()->discrete_close_pin_ != nullptr));
    }

    // DoorControl hooks: what DoorControl's shared code asks the protocol (door_control.h)
    // A press that sends nothing leaves nothing under way to drop
    void door_press_skipped() { }
    // A Close goes out as close_action_() picks it: the close output, CLOSE or the TOGGLE fallback
    static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
    // DryContact calls door_press_out() when a press goes out
    static constexpr bool REPORTS_PRESS_SENT = true;
    // The wait behind a STOP starts when DoorControl queues what waits
    static constexpr bool STOP_WAIT_FROM_SEND = false;
    // With an encoder (no limit switches) it is the only door state source, and its stopped
    // watchdog reports a door that stopped mid-travel. Without one, limit switches report only the
    // ends: DoorControl takes the door as stopped when the wait behind a STOP ends
    static constexpr bool REPORTS_STOPS = ENCODER_FITTED;
    // No press is matched to the report that answers it: DoorControl acts on the reported state
    template <typename Door>
    static constexpr bool press_unanswered(Door&) { return false; }
    template <typename Door>
    static DoorState door_state_ahead(Door& door) { return *door.door_state; }
    // The closed limit or the encoder shows CLOSED: no mark is kept of whether the door left it
    template <typename Door>
    static DoorState door_state_received(Door&, DoorState reported, bool) { return reported; }
    template <typename Door>
    static void door_position_restored(Door&, float) { }
    template <typename Door>
    static void encoder_step(Door&, int16_t) { }
    // Nothing to read back after an end only the encoder shows
    template <typename Door>
    static void encoder_end_inferred(Door&, DoorState) { }
    // Without an encoder nothing shows what a press does, so the press is planned from the last
    // state (definitions in dry_contact_presses_impl.h, compiled with DoorControl's by ratgdo.cpp).
    // An Open or a Close that takes more than one press: true when the presses are under way
    template <typename Door>
    static inline bool ESPHOME_ALWAYS_INLINE multi_press(Door& door, DoorAction command, DoorAction press)
    {
        if constexpr (ENCODER_FITTED) {
            return false; // the encoder sees where a press sends the door
        } else {
            return start_multi_press_(door, command, press);
        }
    }
    // Every command calls off an Open or Close waiting to run again
    template <typename Door>
    static inline void ESPHOME_ALWAYS_INLINE cancel_rerun(Door& door)
    {
        if constexpr (!ENCODER_FITTED) {
            cancel_rerun_(door);
        }
    }
    // A move to a position (delta from where the door is) whose press would send a door stopped
    // mid-travel the other way: not sent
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
    // A STOP that went out at once and reversed the door (its state no longer `before`): nothing
    // comes to rest for a command to wait behind (door_press_out() drops one waiting behind a STOP
    // sent later)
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
    // The hooks below follow ENCODER_FITTED. With an encoder (no limit switches) it is the only door
    // state source, and its stopped watchdog ends every move and reports a door that stopped
    // mid-travel. Without one, limit switches report only the ends (definitions in
    // dry_contact_presses_impl.h).
    // Before DoorControl arms the wait behind a STOP (expiry_ms): true when no expiry is armed, as
    // the stopped watchdog ends the move
    template <typename Door>
    static inline bool ESPHOME_ALWAYS_INLINE stop_wait_on_encoder(Door& door, uint32_t& expiry_ms);
    static constexpr bool CORRECTS_DIRECTION = ENCODER_FITTED && ENC_DIRECTION_CORRECTION_ENABLED;
    // The wrong-direction correction: with one button the opener picks the way, so a door that goes
    // the other way from the command is stopped and the command sent again. An Open or a Close while
    // the door already moves its way: the direction to correct to
    template <typename Door>
    static inline void ESPHOME_ALWAYS_INLINE correction_dir_set(Door& door, DoorPending next);
    // An Open or a Close (next) while the correction waits to stop a door going that way: true when
    // it was called off instead
    template <typename Door>
    static bool correction_goes_way(Door& door, DoorPending next, DoorAction cancelled);
    // The pending action was dropped: the correction's STOP goes with it
    template <typename Door>
    static inline void ESPHOME_ALWAYS_INLINE correction_called_off(Door& door);
    // The encoder shows the door moving: stop it if it goes the wrong way, and send the command again
    template <typename Door>
    static inline void ESPHOME_ALWAYS_INLINE correct_direction(Door& door, DoorState in_motion, int8_t effective_dir, bool calibrated);
    // A press called off unsent while the door moves
    template <typename Door>
    static inline void ESPHOME_ALWAYS_INLINE press_called_off_moving(Door& door);
    // The door stopped with a Close waiting behind the STOP: true when this sent the Close
    template <typename Door>
    static inline bool ESPHOME_ALWAYS_INLINE close_after_stop(Door& door);
    // The encoder's first step of a move
    template <typename Door>
    static inline void ESPHOME_ALWAYS_INLINE encoder_move_started(Door& door);
    // The encoder's stopped watchdog fired: the door is at rest
    template <typename Door>
    static inline void ESPHOME_ALWAYS_INLINE encoder_stopped(Door& door);
    // The encoder count's first state, before the door's state is known: with an encoder, an end a
    // calibration finished at is taken as the door's state (what sync() derives at a calibrated boot)
    template <typename Door>
    static inline void ESPHOME_ALWAYS_INLINE encoder_state_first(Door& door, DoorState state);
    // The encoder is the only door state source: the end it shows is the door's
    template <typename Door>
    static constexpr bool encoder_owns_ends(Door&) { return true; }
    // ... and a calibration move reports motion too, so a Stop is accepted
    template <typename Door>
    static constexpr bool encoder_reports_motion(Door&, bool) { return true; }
    // When a move ended and began, for the learned durations: with an encoder, at its last and first
    // steps; otherwise now
    template <typename Door>
    static inline uint32_t ESPHOME_ALWAYS_INLINE move_arrived_ms(Door& door, uint32_t now);
    template <typename Door>
    static inline uint32_t ESPHOME_ALWAYS_INLINE move_started_ms(Door& door, uint32_t now);
    // A move's first steps, before the door reads moving (encoder only)
    template <typename Door>
    static inline bool ESPHOME_ALWAYS_INLINE move_first_steps(Door& door);
    // A Toggle sent with an action pending: true when this dealt with it (DoorControl otherwise
    // drops it)
    template <typename Door>
    static inline bool ESPHOME_ALWAYS_INLINE toggle_pending(Door& door);
    // No opener reports a direction: the Encoder Reverse switch sets it, and nothing more is saved
    static constexpr bool LEARNS_ENCODER_DIRECTION = false;
    // A beam pin reading is shown as it is: no other source counts with it, and none ages out
    template <typename Door>
    static void obstruction_checked(Door&, uint32_t) { }
    template <typename Door>
    static ObstructionState pin_obstruction_state(Door&, bool obstructed) { return obstructed ? ObstructionState::OBSTRUCTED : ObstructionState::CLEAR; }
    template <typename Door>
    static void encoder_direction_learned(Door&, bool) { }
    template <typename Door>
    static bool encoder_direction_known(Door&) { return false; }
    template <typename Door>
    static void encoder_direction_loaded(Door&, uint8_t) { }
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
    static void cancel_rerun_(Door& door);
    template <typename Door>
    static void warn_press_reverses_move_(Door& door, float position);
    static constexpr float BEAM_BREAK_MARGIN = 3; // pulses per check below the learned rate
    static constexpr uint8_t PULSE_AVERAGE_CHECKS = 40; // checks per block average, about 2 s
    // Beam break checks, about 1 s of them, after which the sensor is taken to pulse slower
    static constexpr uint8_t SLOWER_SENSOR_CHECKS = 20;
    // ...out of this many recent checks: a sensor whose rate sits on the threshold still counts
    // below it two checks in three, while one walking through the beam is gone within 20 checks
    static constexpr uint8_t SLOWER_SENSOR_WINDOW = 30;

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
    // press before it would start it again
    void drop_waiting_stop_(bool reached)
    {
        if (reached && this->waiting_ == DoorAction::STOP) {
            this->waiting_ = DoorAction::UNKNOWN;
        }
    }
    // Drives action's outputs high, then releases them after PRESS_MS
    void press_(DoorAction action);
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
    uint8_t pulse_checks_ { 0 };
    // The action whose press holds the outputs or has just released them (TIMEOUT_DRY_CONTACT_PRESS
    // pending); UNKNOWN once the line is free
    DoorAction pressed_ { DoorAction::UNKNOWN };
    // The action waiting for that press to end, UNKNOWN for none
    DoorAction waiting_ { DoorAction::UNKNOWN };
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
};

} // namespace esphome::ratgdo::dry_contact

#endif // PROTOCOL_DRYCONTACT
