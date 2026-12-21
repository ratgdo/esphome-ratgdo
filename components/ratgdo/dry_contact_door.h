#pragma once

#ifdef PROTOCOL_DRYCONTACT

#include "ratgdo_state.h"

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
// at the break can still read clear), and the opener's reversal then calls the press off
static constexpr uint32_t OBSTRUCTION_READ_MS = 150;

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
    // DoorControl calls off a door command not yet sent. A press waiting for the one before it
    // (waiting_) is not called off here yet, see #836
    DoorAction cancel_queued_door_commands() { return DoorAction::UNKNOWN; }
    void set_open_limit(bool state);
    void set_close_limit(bool state);
    void send_door_state();
    // Subscribes on_obstructed() to obstruction_state turning OBSTRUCTED (DryContact::setup())
    void watch_obstruction();
    // obstruction_state turned OBSTRUCTED: an opener reverses a closing door when its obstruction
    // sensor trips
    void on_obstructed();
    // Whether an obstruction check (pulses counted over elapsed_ms; awake: the sensor has not read
    // asleep for the last ASLEEP_SETTLE_MS) is a brief beam break, see dry_contact_door_impl.h
    bool beam_break(uint32_t pulses, uint32_t elapsed_ms, bool awake);
    // Whether a door action now waits for the press before it to release
    bool press_waits() const { return this->pressed_ != DoorAction::UNKNOWN; }
    // Whether a press due now waits OBSTRUCTION_READ_MS for obstruction_loop() to read a beam
    // break from just before it: an obstruction sensor is fitted and the door closes
    bool obstruction_read_due() { return this->parent_()->obstruction_sensor_fitted() && this->closing_(); }
    // Whether OPEN or CLOSE drives an opener input of its own (discrete_controls); otherwise it is
    // a press of the single button, which a stopped opener answers by reversing its last move.
    // The board's discrete outputs are configured either way, so a pin alone does not say
    bool has_output_for(DoorAction action)
    {
        return this->host_()->discrete_controls_
            && ((action == DoorAction::OPEN && this->host_()->discrete_open_pin_ != nullptr)
                || (action == DoorAction::CLOSE && this->host_()->discrete_close_pin_ != nullptr));
    }

protected:
    static constexpr float BEAM_BREAK_MARGIN = 3; // pulses per check below the learned rate
    static constexpr uint8_t PULSE_AVERAGE_CHECKS = 40; // checks per block average, about 2 s
    // Beam break checks, about 1 s of them, after which the sensor is taken to pulse slower
    static constexpr uint8_t SLOWER_SENSOR_CHECKS = 20;
    // ...out of this many recent checks: a sensor whose rate sits on the threshold still counts
    // below it two checks in three, while one walking through the beam is gone within 20 checks
    static constexpr uint8_t SLOWER_SENSOR_WINDOW = 30;
    // A beam break held while the door rests STOPPED (an opener pausing before it reverses, a
    // second or two), and through a close the opener makes from there, ends after this long,
    // however often the checks come: a sensor that now pulses slower is then learned at rest
    static constexpr uint16_t STOPPED_HOLD_MS = 30000;

    void clear_low_run_()
    {
        this->low_history_ = 0;
        this->low_sum_ = 0;
        this->low_checks_ = 0;
        this->stopped_hold_ms_ = 0;
    }

    // Starts a new block average from avg
    void set_pulse_average_(float avg)
    {
        this->pulse_average_ = avg;
        this->pulse_sum_ = 0;
        this->pulse_checks_ = 0;
    }
    // The last press wins: the press waiting for the one before it to release is replaced by
    // action, or called off with UNKNOWN. A STOP replaced or called off so never goes out, so on
    // encoder builds its position stop marker is cleared (unsent_stop_dropped())
    void replace_waiting_(DoorAction action)
    {
#ifdef RATGDO_USE_ENCODER
        if (this->waiting_ == DoorAction::STOP && action != DoorAction::STOP) {
            this->parent_()->unsent_stop_dropped();
        }
#endif
        this->waiting_ = action;
    }
    // A limit turned on (reached): the door is at rest there, and a Stop still waiting for the
    // press before it would start it again
    void drop_waiting_stop_(bool reached)
    {
        if (reached && this->waiting_ == DoorAction::STOP) {
            this->replace_waiting_(DoorAction::UNKNOWN);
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
    // Whether the door closes, as far as an obstruction goes: with an encoder, also once it has
    // counted the opener's reversal as a wrong-way start and the correction of the close waits.
    // Without one, also while the close output still holds the line with a press waiting that
    // already reads OPENING: it has not gone out. Not once a limit reports the door at rest
    bool closing_()
    {
#ifdef RATGDO_USE_ENCODER
        if (this->parent_()->correcting_a_close()) {
            return true;
        }
#else
        if (*this->parent_()->door_state == DoorState::OPENING && this->waiting_ != DoorAction::UNKNOWN && this->pressed_ == DoorAction::CLOSE
            && this->has_output_for(DoorAction::CLOSE)) {
            return true;
        }
#endif
        return *this->parent_()->door_state == DoorState::CLOSING;
    }

    // Learned obstruction pulse rate, see beam_break()
    float pulse_average_ { 0 }; // pulses per check period, 0 until learned
    float pulse_sum_ { 0 };
    float low_sum_ { 0 }; // of the beam break checks since the latest run of them began
    uint32_t low_history_ { 0 }; // one bit per recent closing check, set for a beam break
    uint16_t low_checks_ { 0 };
    uint16_t stopped_hold_ms_ { 0 }; // how long a held beam break has held since a rest STOPPED, to STOPPED_HOLD_MS
    uint8_t pulse_checks_ { 0 };
    // The action whose press holds the outputs or has just released them (TIMEOUT_DRY_CONTACT_PRESS
    // pending); UNKNOWN once the line is free
    DoorAction pressed_ { DoorAction::UNKNOWN };
    // The action waiting for that press to end, UNKNOWN for none
    DoorAction waiting_ { DoorAction::UNKNOWN };
#ifdef RATGDO_USE_ENCODER
    // An obstruction reversal was reported while the encoder still counted the door closing, at
    // this count (count_toward_open()); cleared once it counts the reversal or the door closing on
    int16_t reported_count_ { 0 };
    bool reported_ { false };
    // Steps the door may still be counted further down after the report, coasting before it
    // reverses: as many as the encoder takes to count a change of direction
    static constexpr int16_t REPORTED_COAST_STEPS = 3;
#endif
};

} // namespace esphome::ratgdo::dry_contact

#endif // PROTOCOL_DRYCONTACT
