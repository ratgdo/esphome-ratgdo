#pragma once

#include <algorithm>
#include <cstdint>
#include <cstdlib>

#include "esphome/core/defines.h"
#include "esphome/core/helpers.h"
#include "ratgdo_state.h"

#ifdef RATGDO_USE_ENCODER

namespace esphome::ratgdo {

// Calibration data persisted in NVS.
// int16_t is sufficient: typical travel is 12-18 pulses so even with decades
// of floating-bound drift the values stay well within ±32767.
struct __attribute__((packed)) RATGDOEncoderSettings {
    // min_calibrated: bit 0 the end, bits 1 and 2 the direction Security+ 2.0 learned (dry contact
    // boards restore theirs from the Encoder Reverse switch). A calibration saved before had 0 or 1
    // there: the direction unknown
    static constexpr uint8_t CALIBRATED = 1 << 0;
    static constexpr uint8_t DIRECTION_KNOWN = 1 << 1;
    static constexpr uint8_t REVERSE = 1 << 2;

    int16_t min;
    int16_t max;
    int16_t last;
    uint8_t min_calibrated;
    uint8_t max_calibrated;
};
static_assert(sizeof(RATGDOEncoderSettings) == 8, "the saved calibration keeps its layout");

// What ratgdo knows about the encoder: where the count is, the ends learned, which way it moves and
// when it last stepped. Held by value in RATGDOComponent (the tests' FakeHost), which keeps the pins,
// the ISR's state, the sensor and the saved settings. The members go from large to small, so no
// padding lies between them, and the bits share one byte
struct EncoderTracker {
    // The door is declared stopped when no step arrives for twice the largest gap between steps of
    // this move, but at least STOPPED_WAIT_MIN_MS and at most STOPPED_WAIT_MAX_MS. Before the move has
    // a gap of its own, the last real move's (one with MIN_MOVE_GAPS gaps, not a wobble) times it, or
    // the maximum until one is known after boot, so a slow door (one step every 2 s or more) is not
    // declared stopped between steps.
    static constexpr uint32_t STOPPED_WAIT_MIN_MS = 2000;
    static constexpr uint32_t STOPPED_WAIT_MAX_MS = 10000;
    static constexpr uint8_t MIN_MOVE_GAPS = 3;
    // Consecutive steps the other way that confirm a reversal mid-travel, not an oscillation
    static constexpr int8_t REVERSAL_STEPS = 3;

    // The count now is count. Returns the steps since the last one, for step() if not 0
    int16_t count_to(int16_t count)
    {
        const int16_t steps = static_cast<int16_t>(count - this->last);
        this->last = count;
        return steps;
    }

    // The count changed by steps (not 0) at now. Returns whether this began a move
    bool step(int16_t steps, uint32_t now)
    {
        const int8_t dir = (steps > 0) ? 1 : -1;
        const bool begins = !this->moving();

        // The largest gap between steps that carry on in the same direction within this move times the
        // wait for its stop. A first step, or one after a turn, is not a gap: the door may have paused
        if (!begins && dir == this->last_dir) {
            const uint32_t gap = now - this->last_step_ms;
            if (gap <= STOPPED_WAIT_MAX_MS) {
                this->move_gap_ms = std::max<uint16_t>(this->move_gap_ms, gap);
                if (this->move_gaps < UINT8_MAX) {
                    this->move_gaps++;
                }
            }
        }
        this->last_step_ms = now;
        this->last_dir = dir;

        // The first step of a move gives its direction. After that only REVERSAL_STEPS consecutive
        // steps the other way change it, which filters oscillations
        if (dir == this->travel_dir) {
            this->reverse_count = 0;
        } else if (begins || ++this->reverse_count >= REVERSAL_STEPS) {
            this->travel_dir = dir;
            this->reverse_count = 0;
#if defined(PROTOCOL_SECPLUSV1) || defined(PROTOCOL_SECPLUSV2)
            this->dir_new = true;
#endif
        }
        return begins;
    }

    // The door stopped, so the next step begins a move. Returns whether this was a real move, whose
    // largest gap then times the next one's first step, and not a wobble of a few steps
    bool end_move()
    {
        const bool real = this->move_gaps >= MIN_MOVE_GAPS;
        if (real) {
            this->last_move_gap_ms = this->move_gap_ms;
        }
        this->move_gap_ms = 0;
        this->move_gaps = 0;
        this->travel_dir = 0;
        return real;
    }

    // A move is under way: a step came, and no end_move() since
    bool moving() const { return this->travel_dir != 0; }
    // The same, with a step in the last STOPPED_WAIT_MIN_MS
    bool moving_at(uint32_t now) const { return this->moving() && now - this->last_step_ms < STOPPED_WAIT_MIN_MS; }
    // The latest step goes the way of the move, which can be one before a turn not confirmed yet
    bool steady() const { return this->moving() && this->last_dir == this->travel_dir; }
    // The way of the move, as the door goes; only while moving()
    bool opening() const { return (this->travel_dir > 0) != static_cast<bool>(this->reverse); }

    // How long to wait for the next step before the door is taken as stopped. Openers slow down near
    // the limit to arrive quietly (soft stop), so the gaps grow at the end of every move: the largest
    // one sets the wait, never a fixed time or the first gap. This move's gaps once it has one, so a
    // fast move after a slow one is not held
    uint32_t stopped_wait_ms() const
    {
        const uint32_t gap = this->move_gap_ms != 0 ? this->move_gap_ms : this->last_move_gap_ms;
        if (gap == 0) {
            return STOPPED_WAIT_MAX_MS;
        }
        return clamp(2 * gap, STOPPED_WAIT_MIN_MS, STOPPED_WAIT_MAX_MS);
    }

    // A stop at each end was learned
    bool ends_known() const { return this->min_cal && this->max_cal; }
    // Both ends are known and apart, so the count gives a position
    bool calibrated() const { return this->ends_known() && this->max != this->min; }
    // The count is past an end learned: a saved one no longer fits
    bool outside_ends() const { return (this->min_cal && this->last < this->min) || (this->max_cal && this->last > this->max); }
    // The count went past the end it was moving towards, the lower one if decreasing
    bool past_end(bool decreasing) const { return decreasing ? this->last < this->min : this->last > this->max; }

    inline int16_t ESPHOME_ALWAYS_INLINE closed_count() const { return this->reverse ? this->max : this->min; }
    inline int16_t ESPHOME_ALWAYS_INLINE open_count() const { return this->reverse ? this->min : this->max; }
    inline int16_t ESPHOME_ALWAYS_INLINE steps_to_closed() const { return static_cast<int16_t>(std::abs(this->last - this->closed_count())); }
    inline int16_t ESPHOME_ALWAYS_INLINE steps_to_open() const { return static_cast<int16_t>(std::abs(this->last - this->open_count())); }

    // Once calibrated: the end the count is at, within a step, or STOPPED between them
    inline DoorState ESPHOME_ALWAYS_INLINE end_here() const
    {
        const int16_t to_closed = this->steps_to_closed();
        const int16_t to_open = this->steps_to_open();
        if (to_closed <= 1 && to_closed <= to_open) {
            return DoorState::CLOSED;
        }
        return to_open <= 1 ? DoorState::OPEN : DoorState::STOPPED;
    }

    // Once calibrated: where the count puts the door, 0 closed to 1 open
    inline float ESPHOME_ALWAYS_INLINE position() const { return this->position_at_(this->fraction_()); }

    // The same while the door moves: within a step of an end it is at the end
    float moving_position() const
    {
        const int16_t to_min = static_cast<int16_t>(std::abs(this->last - this->min));
        const int16_t to_max = static_cast<int16_t>(std::abs(this->last - this->max));
        const bool at_min = to_min <= 1 && to_min <= to_max;
        return this->position_at_(at_min ? 0.0f : to_max <= 1 ? 1.0f
                                                              : this->fraction_());
    }

    // Whether a stop at the lower end, or the upper one, was learned
    bool end_known(bool lower) const { return lower ? this->min_cal : this->max_cal; }
    // The door stopped by itself at the lower end, or the upper one: the count here is that end
    void learn_end(bool lower)
    {
        if (lower) {
            this->min = this->last;
            this->min_cal = true;
        } else {
            this->max = this->last;
            this->max_cal = true;
        }
    }

    // Forget the ends and count from 0 here. The direction learned stays: it is not part of the
    // calibration. A move under way keeps its direction too, unless forget_move() follows
    void reset()
    {
        // Where the door sat before the steps not yet shown as motion, on the new count
        this->rest_count -= this->last;
        this->min = this->max = this->last = 0;
        this->min_cal = this->max_cal = false;
    }
    // The steps taken were no move, or one that is over: end_move() then finds none
    void forget_move()
    {
        this->travel_dir = 0;
        this->move_gaps = 0;
    }

    RATGDOEncoderSettings settings() const
    {
        RATGDOEncoderSettings s;
        s.min = this->min;
        s.max = this->max;
        s.last = this->last;
        s.min_calibrated = this->min_cal;
#ifdef PROTOCOL_SECPLUSV2
        if (this->dir_known) {
            s.min_calibrated |= RATGDOEncoderSettings::DIRECTION_KNOWN | (this->reverse ? RATGDOEncoderSettings::REVERSE : 0);
        }
#endif
        s.max_calibrated = this->max_cal;
        return s;
    }
    inline void ESPHOME_ALWAYS_INLINE load(const RATGDOEncoderSettings& saved)
    {
        this->min = saved.min;
        this->max = saved.max;
        this->last = saved.last;
        this->min_cal = (saved.min_calibrated & RATGDOEncoderSettings::CALIBRATED) != 0;
        this->max_cal = (saved.max_calibrated & RATGDOEncoderSettings::CALIBRATED) != 0;
#ifdef PROTOCOL_SECPLUSV2
        this->dir_known = (saved.min_calibrated & RATGDOEncoderSettings::DIRECTION_KNOWN) != 0;
        this->reverse = (saved.min_calibrated & RATGDOEncoderSettings::REVERSE) != 0;
#endif
    }

    uint32_t last_step_ms { 0 };
    uint32_t stop_commanded_ms { 0 }; // when ratgdo sent a pulse that can stop the door mid-travel; 0 if none
    int16_t min { 0 }; // the ends: the lowest and the highest count, whatever reverse says
    int16_t max { 0 };
    int16_t last { 0 }; // the count now
    int16_t rest_count { 0 }; // the count where the door sat when the motion wait was armed
    uint16_t move_gap_ms { 0 }; // largest gap between steps of the current move
    uint16_t last_move_gap_ms { 0 }; // largest gap of the last real move (MIN_MOVE_GAPS)
    uint8_t move_gaps { 0 }; // gaps measured in the current move
    int8_t last_dir { 0 }; // sign of last delta: +1 increasing, -1 decreasing
    int8_t travel_dir { 0 }; // direction of current/last move, latched from first tick; immune to end-of-travel oscillation
    int8_t reverse_count { 0 }; // consecutive steps opposite to travel_dir; used to confirm real reversals
#ifdef PROTOCOL_DRYCONTACT
    int8_t intended_dir { 0 }; // intended motion: +1=open, -1=close, 0=none
#endif
    uint8_t reverse : 1 { 0 }; // the count goes down as the door opens
    uint8_t min_cal : 1 { 0 };
    uint8_t max_cal : 1 { 0 };
    uint8_t first_update : 1 { 0 }; // set in set_encoder_sensor(): the saved count is not checked yet
    uint8_t position_stop_pending : 1 { 0 };
#ifdef PROTOCOL_SECPLUSV2
    uint8_t dir_known : 1 { 0 }; // reverse learned from a move, now or before the boot
#endif
#if defined(PROTOCOL_SECPLUSV1) || defined(PROTOCOL_SECPLUSV2)
    uint8_t dir_new : 1 { 0 }; // travel_dir was latched since the opener's last report
#endif
#ifdef PROTOCOL_DRYCONTACT
    // intended_dir as the last press went out: a waiting press called off leaves it so
    int8_t sent_dir : 2 { 0 };
#endif

private:
    // The count from the lower end (0) to the upper one (1)
    inline float ESPHOME_ALWAYS_INLINE fraction_() const { return static_cast<float>(this->last - this->min) / static_cast<float>(this->max - this->min); }
    float position_at_(float fraction) const { return clamp(this->reverse ? 1.0f - fraction : fraction, 0.0f, 1.0f); }
};
static_assert(sizeof(EncoderTracker) <= 28, "EncoderTracker grew: every encoder board pays for it in RAM");

} // namespace esphome::ratgdo

#endif // RATGDO_USE_ENCODER
