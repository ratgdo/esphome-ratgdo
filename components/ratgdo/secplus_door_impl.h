#pragma once

// The hooks in SecplusSharedHooks (secplus_door.h) that need more than a line: the encoder direction
// both Security+ protocols learn from the opener's reports. Compiled once, with DoorControl's
// definitions, by ratgdo.cpp, which defines RATGDO_SECPLUS_DOOR_IMPL and supplies TAG (the guard keeps
// them out of ESPHome's main.cpp). Door is the RATGDOComponent the door belongs to (the tests'
// FakeHost), reached as SecplusSharedHooks is its friend.

#ifdef RATGDO_SECPLUS_DOOR_IMPL

#include "secplus_door.h"

namespace esphome::ratgdo {

template <typename Door>
void SecplusSharedHooks::door_state_changing(Door& door, DoorState state, uint32_t now)
{
#ifdef RATGDO_USE_ENCODER // ENC_STOPPED_WATCHDOG_MS is declared on encoder builds only
    if (door.encoder_sensor_ != nullptr) {
        if (state == DoorState::OPENING || state == DoorState::CLOSING) {
            // Only a direction from this move counts: the stopped watchdog can wait longer than the
            // pause before the next move, so the last move's direction may still be latched, and the
            // first steps of a reversal do not flip the latch yet
            if (door.enc_travel_dir_ != 0 && door.enc_last_dir_ == door.enc_travel_dir_
                && now - door.enc_last_step_ms_ <= ENC_STOPPED_WATCHDOG_MS) {
                bool enc_is_opening = (door.enc_travel_dir_ > 0) ? !door.flags_.reverse_encoder : door.flags_.reverse_encoder;
                bool proto_is_opening = (state == DoorState::OPENING);
                if (enc_is_opening != proto_is_opening) {
                    door.flags_.reverse_encoder = !door.flags_.reverse_encoder;
                    ESP_LOGI(TAG, "Auto-calibrated encoder direction: reverse_encoder=%d", door.flags_.reverse_encoder);

                    if (door.encoder_door_state_ == DoorState::OPENING)
                        door.encoder_door_state_ = DoorState::CLOSING;
                    else if (door.encoder_door_state_ == DoorState::CLOSING)
                        door.encoder_door_state_ = DoorState::OPENING;
                }
                decltype(door.protocol_)::encoder_direction_learned(door, enc_is_opening != proto_is_opening);
            }
        }
    }
#endif
}

} // namespace esphome::ratgdo

#endif // RATGDO_SECPLUS_DOOR_IMPL
