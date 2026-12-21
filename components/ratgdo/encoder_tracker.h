#pragma once

#include <cstdint>

#include "esphome/core/defines.h"

#ifdef RATGDO_USE_ENCODER

namespace esphome::ratgdo {

// What ratgdo knows about the encoder: where the count is, the ends learned, which way it moves and
// when it last stepped. Held by value in RATGDOComponent (the tests' FakeHost), which keeps the pins,
// the ISR's state, the sensor and the saved settings. The members go from large to small, so no
// padding lies between them, and the bits share one byte
struct EncoderTracker {
    uint32_t last_step_ms { 0 };
    uint32_t stop_commanded_ms { 0 }; // when ratgdo sent a pulse that can stop the door mid-travel; 0 if none
    int16_t min { 0 }; // the ends: the lowest and the highest count, whatever reverse says
    int16_t max { 0 };
    int16_t last { 0 }; // the count now
    int16_t rest_count { 0 }; // the count where the door sat when the motion wait was armed
    uint16_t move_gap_ms { 0 }; // largest gap between steps of the current move
    uint16_t last_move_gap_ms { 0 }; // largest gap of the last move with ENC_MIN_MOVE_GAPS gaps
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
    // travel_dir as the opener last reported the door at rest, or SecplusSharedHooks::ENC_DIR_MOVING
    int8_t reported_dir : 2 { 0 };
#endif
#ifdef PROTOCOL_DRYCONTACT
    // intended_dir as the last press went out: a waiting press called off leaves it so
    int8_t sent_dir : 2 { 0 };
#endif
};
static_assert(sizeof(EncoderTracker) <= 28, "EncoderTracker grew: every encoder board pays for it in RAM");

} // namespace esphome::ratgdo

#endif // RATGDO_USE_ENCODER
