#pragma once

// Definitions for Secplus2Door (secplus2_door.h). secplus2.cpp defines RATGDO_SECPLUS2_DOOR_IMPL and
// includes this once; the guard keeps it out of the main.cpp ESPHome generates, which includes every
// header in the component. The including file supplies TAG and the ESP_LOG macros. Host supplies
// send_command(Command), transmit_packet(const Command&) (false on a busy line),
// increment_rolling_code_counter() and ratgdo_ (received() for each state, set_timeout()).

#ifdef RATGDO_SECPLUS2_DOOR_IMPL

#include "secplus2_door.h"

namespace esphome::ratgdo::secplus2 {

template <typename Host>
void Secplus2Door<Host>::door_action(DoorAction action)
{
    if (action == DoorAction::UNKNOWN) {
        return;
    }
    this->door_command(action);
}

template <typename Host>
void Secplus2Door<Host>::door_command(DoorAction action)
{
    this->host_()->send_command(Command(CommandType::DOOR_ACTION, static_cast<uint8_t>(action), 1, 1));
}

// A door press: the release (byte1 0) is sent by transmit_queued(), never queued
inline bool is_door_press(const Command& cmd) { return cmd.type == CommandType::DOOR_ACTION && cmd.byte1 == 1; }
// A newer command of these types makes a queued one of the same type stale
inline bool replaces_queued(CommandType type)
{
    return type == CommandType::DOOR_ACTION || type == CommandType::LIGHT || type == CommandType::LOCK;
}
// Asking again before the answer to a queued query changes nothing
inline bool is_query(CommandType type)
{
    return type == CommandType::GET_STATUS || type == CommandType::GET_OPENINGS || type == CommandType::GET_PAIRED_DEVICES;
}

template <typename Host>
void Secplus2Door<Host>::queue_command(const Command& cmd)
{
    if (is_query(cmd.type)) {
        for (uint8_t i = 0; i < this->queue_count_; i++) {
            const Command& q = this->queue_[i];
            if (q.type == cmd.type && q.nibble == cmd.nibble && q.byte1 == cmd.byte1 && q.byte2 == cmd.byte2) {
                return;
            }
        }
    } else if (replaces_queued(cmd.type)) {
        uint8_t kept = 0;
        for (uint8_t i = 0; i < this->queue_count_; i++) {
            if (this->queue_[i].type == cmd.type) {
                ESP_LOGD(TAG, "Replacing queued command: %s", LOG_STR_ARG(CommandType_to_string(cmd.type)));
            } else {
                this->queue_[kept++] = this->queue_[i];
            }
        }
        this->queue_count_ = kept;
    }
    if (this->queue_count_ == COMMAND_QUEUE_SIZE) {
        ESP_LOGW(TAG, "Command queue full, dropping command: %s", LOG_STR_ARG(CommandType_to_string(cmd.type)));
        return;
    }
    this->queue_[this->queue_count_++] = cmd;
    this->transmit_queued();
}

template <typename Host>
bool Secplus2Door<Host>::transmit_queued()
{
    for (;;) {
        if (this->release_ == ReleaseState::DUE) {
            // Same rolling code as the press; the next packet takes the following one
            if (!this->host_()->transmit_packet(Command(CommandType::DOOR_ACTION, this->release_nibble_, 0, 1))) {
                return false;
            }
            this->release_ = ReleaseState::NONE;
            this->host_()->increment_rolling_code_counter();
            continue;
        }
        if (this->release_ == ReleaseState::WAITING || this->queue_count_ == 0) {
            return true;
        }
        const Command cmd = this->queue_[0];
        if (!this->host_()->transmit_packet(cmd)) {
            return false;
        }
        this->queue_count_--;
        for (uint8_t i = 0; i < this->queue_count_; i++) {
            this->queue_[i] = this->queue_[i + 1];
        }
        if (is_door_press(cmd)) {
            this->release_ = ReleaseState::WAITING;
            this->release_nibble_ = cmd.nibble;
            this->host_()->ratgdo_->set_timeout(150, [this] {
                this->release_ = ReleaseState::DUE;
                this->transmit_queued();
            });
        } else {
            this->host_()->increment_rolling_code_counter();
        }
    }
}

template <typename Host>
void Secplus2Door<Host>::status_received(const Command& cmd)
{
    this->host_()->ratgdo_->received(to_DoorState(cmd.nibble, DoorState::UNKNOWN));
    this->host_()->ratgdo_->received(to_LightState((cmd.byte2 >> 1) & 1, LightState::UNKNOWN));
    this->host_()->ratgdo_->received(to_LockState((cmd.byte2 & 1), LockState::UNKNOWN));
    // ESP_LOGD(TAG, "Obstruction: reading from byte2, bit2, status=%d", ((byte2 >> 2) & 1) == 1);
    this->host_()->ratgdo_->received(to_ObstructionState((cmd.byte1 >> 6) & 1, ObstructionState::UNKNOWN));
    this->host_()->ratgdo_->received(to_LearnState((cmd.byte2 >> 5) & 1, LearnState::UNKNOWN));
}

} // namespace esphome::ratgdo::secplus2

#endif // RATGDO_SECPLUS2_DOOR_IMPL
