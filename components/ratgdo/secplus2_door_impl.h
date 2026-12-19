#pragma once

// Definitions for Secplus2Door (secplus2_door.h). secplus2.cpp defines RATGDO_SECPLUS2_DOOR_IMPL and
// includes this once; the guard keeps it out of the main.cpp ESPHome generates, which includes every
// header in the component. The including file supplies TAG and the ESP_LOG macros. Host supplies
// send_command(Command), transmit_packet(const Command&) (false on a busy line),
// increment_rolling_code_counter(), query_status(), query_openings(), query_paired_devices(kind)
// and ratgdo_ (received() for each state, set_timeout(), door_state, openings, paired_*).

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

template <typename Host>
uint8_t Secplus2Door<Host>::query_first_unsynced()
{
    // One query per pass: the sync timer comes back for the next one
    auto* ratgdo = this->host_()->ratgdo_;
    if (*ratgdo->door_state == DoorState::UNKNOWN) {
        this->host_()->query_status();
        return 0;
    }
    if (*ratgdo->openings == 0) {
        this->host_()->query_openings();
        return 1;
    }
    // ALL through ACCESSORY, as PairedDevice 0 to 4
    const uint8_t paired[] = { *ratgdo->paired_total, *ratgdo->paired_remotes, *ratgdo->paired_keypads,
        *ratgdo->paired_wall_controls, *ratgdo->paired_accessories };
    for (uint8_t kind = 0; kind < 5; kind++) {
        if (paired[kind] == PAIRED_DEVICES_UNKNOWN) {
            this->host_()->query_paired_devices(static_cast<PairedDevice>(kind));
            return 2 + kind;
        }
    }
    return SYNC_DONE;
}

// A door press: the release (byte1 0) is sent by transmit_queued(), never queued
inline bool is_door_press(const Command& cmd) { return cmd.type == CommandType::DOOR_ACTION && cmd.byte1 == 1; }
// A newer command of these types makes a queued one of the same type stale
inline bool replaces_queued(CommandType type)
{
    return type == CommandType::DOOR_ACTION || type == CommandType::LIGHT || type == CommandType::LOCK;
}
// The relative action of a door, light or lock command; the others are absolute
static constexpr uint8_t TOGGLE_NIBBLE = static_cast<uint8_t>(DoorAction::TOGGLE);
static_assert(static_cast<uint8_t>(LightAction::TOGGLE) == TOGGLE_NIBBLE && static_cast<uint8_t>(LockAction::TOGGLE) == TOGGLE_NIBBLE,
    "door, light and lock commands share the toggle nibble");
// Asking again before the answer to a queued query changes nothing
inline bool is_query(CommandType type)
{
    return type == CommandType::GET_STATUS || type == CommandType::GET_OPENINGS || type == CommandType::GET_PAIRED_DEVICES;
}

template <typename Host>
template <typename Keep>
void Secplus2Door<Host>::filter_queue_(Keep&& keep)
{
    // StaticRingBuffer has no erase: pop each entry once and push back the ones kept
    const uint8_t count = this->queue_.size();
    for (uint8_t i = 0; i < count; i++) {
        const Command cmd = this->queue_.front();
        this->queue_.pop();
        if (keep(cmd, i)) {
            this->queue_.push(cmd);
        } else {
            ESP_LOGD(TAG, "Removed queued command: %s", LOG_STR_ARG(CommandType_to_string(cmd.type)));
        }
    }
}

template <typename Host>
void Secplus2Door<Host>::queue_command(const Command& cmd)
{
    if (is_query(cmd.type)) {
        for (const Command& q : this->queue_) {
            if (q.type == cmd.type && q.nibble == cmd.nibble && q.byte1 == cmd.byte1 && q.byte2 == cmd.byte2) {
                return;
            }
        }
    } else if (replaces_queued(cmd.type) && cmd.nibble == TOGGLE_NIBBLE) {
        // A toggle undoes a queued toggle: neither goes out. Behind an absolute command
        // (OPEN, ON, LOCK, ...) it stays queued, as it toggles from where that one leaves off.
        uint8_t last = COMMAND_QUEUE_SIZE;
        bool last_is_toggle = false;
        uint8_t i = 0;
        for (const Command& q : this->queue_) {
            if (q.type == cmd.type) {
                last = i;
                last_is_toggle = q.nibble == TOGGLE_NIBBLE;
            }
            i++;
        }
        if (last_is_toggle) {
            this->filter_queue_([last](const Command&, uint8_t index) { return index != last; });
            return;
        }
    } else if (replaces_queued(cmd.type)) {
        // An absolute command makes every queued command of its type stale, toggles included
        this->filter_queue_([&cmd](const Command& q, uint8_t) { return q.type != cmd.type; });
    }
    if (!this->queue_.push(cmd)) {
        ESP_LOGW(TAG, "Command queue full, dropping command: %s", LOG_STR_ARG(CommandType_to_string(cmd.type)));
        return;
    }
    this->transmit_queued();
}

template <typename Host>
bool Secplus2Door<Host>::transmit_queued()
{
    // One packet at a time, at least TX_MIN_GAP_MS after the last one went out
    if (millis() - this->last_tx_ms_ < TX_MIN_GAP_MS) {
        return true;
    }
    if (this->release_ == ReleaseState::DUE) {
        // Same rolling code as the press; the next packet takes the following one
        if (!this->host_()->transmit_packet(Command(CommandType::DOOR_ACTION, this->release_nibble_, 0, 1))) {
            return false;
        }
        this->last_tx_ms_ = millis();
        this->release_ = ReleaseState::NONE;
        this->host_()->increment_rolling_code_counter();
        return true;
    }
    if (this->release_ == ReleaseState::WAITING || this->queue_.empty()) {
        return true;
    }
    const Command cmd = this->queue_.front();
    if (!this->host_()->transmit_packet(cmd)) {
        return false;
    }
    this->last_tx_ms_ = millis();
    this->queue_.pop();
    if (is_door_press(cmd)) {
        this->release_ = ReleaseState::WAITING;
        this->release_nibble_ = cmd.nibble;
        this->host_()->ratgdo_->set_timeout(RELEASE_DELAY_MS, [this] {
            this->release_ = ReleaseState::DUE;
            this->transmit_queued();
        });
    } else {
        this->host_()->increment_rolling_code_counter();
    }
    return true;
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
