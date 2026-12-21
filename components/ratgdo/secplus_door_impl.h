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
        const bool moving = state == DoorState::OPENING || state == DoorState::CLOSING;
        if (moving) {
            // Only a direction from this move counts. The opener can report a move before its first
            // step, and the direction latched is then the last move's: the one it reversed, or the one
            // that brought the door to rest, as the stopped watchdog can wait longer than the pause
            // before the next move. The first steps of a reversal do not flip the latch yet either
            const int8_t reported = door.flags_.enc_reported_dir;
            if (reported != ENC_DIR_MOVING && door.enc_travel_dir_ != reported && door.enc_travel_dir_ != 0
                && door.enc_last_dir_ == door.enc_travel_dir_ && now - door.enc_last_step_ms_ <= ENC_STOPPED_WATCHDOG_MS) {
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
        // Not for a state only the encoder shows (the door moved by hand): the opener's report of that
        // move can still come, and teach the direction
        if (state == door.protocol_door_state_) {
            door.flags_.enc_reported_dir = moving ? ENC_DIR_MOVING : door.enc_travel_dir_;
        }
    }
#endif
}

} // namespace esphome::ratgdo

#endif // RATGDO_SECPLUS_DOOR_IMPL
