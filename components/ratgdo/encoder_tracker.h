#pragma once

#include <algorithm>
#include <cstdint>

#include "esphome/core/defines.h"
#include "esphome/core/helpers.h"

#ifdef RATGDO_USE_ENCODER

namespace esphome::ratgdo {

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

    // The count changed by steps (not 0) at now. Returns whether this began a move
    bool step(int16_t steps, uint32_t now)
    {
        const int8_t prev_dir = this->last_dir;
        this->last_dir = (steps > 0) ? 1 : -1;

        // The largest gap between steps that carry on in the same direction within this move times the
        // wait for its stop. A first step, or one after a turn, is not a gap: the door may have paused
        if (this->moving() && this->last_dir == prev_dir) {
            const uint32_t gap = now - this->last_step_ms;
            if (gap <= STOPPED_WAIT_MAX_MS) {
                this->move_gap_ms = std::max<uint16_t>(this->move_gap_ms, gap);
                if (this->move_gaps < UINT8_MAX) {
                    this->move_gaps++;
                }
            }
        }
        this->last_step_ms = now;

        // The first step of a move gives its direction. After that only REVERSAL_STEPS consecutive
        // steps the other way change it, which filters oscillations
        if (!this->moving()) {
            this->latch_direction_();
            return true;
        }
        if (this->last_dir == this->travel_dir) {
            this->reverse_count = 0;
        } else if (++this->reverse_count >= REVERSAL_STEPS) {
            this->latch_direction_();
        }
        return false;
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
    void latch_direction_()
    {
        this->travel_dir = this->last_dir;
        this->reverse_count = 0;
#if defined(PROTOCOL_SECPLUSV1) || defined(PROTOCOL_SECPLUSV2)
        this->dir_new = true;
#endif
    }
};
static_assert(sizeof(EncoderTracker) <= 28, "EncoderTracker grew: every encoder board pays for it in RAM");

} // namespace esphome::ratgdo

#endif // RATGDO_USE_ENCODER
