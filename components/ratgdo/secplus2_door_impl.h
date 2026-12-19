#pragma once

// Definitions for Secplus2Door (secplus2_door.h). secplus2.cpp defines RATGDO_SECPLUS2_DOOR_IMPL and
// includes this once; the guard keeps it out of the main.cpp ESPHome generates, which includes every
// header in the component. The including file supplies TAG and the ESP_LOG macros. Host supplies
// transmit_packet(const Command&, uint32_t code) (false on a busy line), rolling_code(),
// increment_rolling_code_counter(int) and ratgdo_ (received() for each state,
// door_command_dropped(), door_state, openings and paired_*).

#ifdef RATGDO_SECPLUS2_DOOR_IMPL

#include "secplus2_door.h"

#include <algorithm>
#include <cinttypes>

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
    this->queue_command(Command(CommandType::DOOR_ACTION, static_cast<uint8_t>(action), 1, 1));
}

template <typename Host>
void Secplus2Door<Host>::query_paired_devices(PairedDevice kind)
{
    ESP_LOGD(TAG, "Query paired devices of type: %s", LOG_STR_ARG(PairedDevice_to_string(kind)));
    this->queue_command(Command(CommandType::GET_PAIRED_DEVICES, static_cast<uint8_t>(kind)));
}

template <typename Host>
void Secplus2Door<Host>::query_paired_devices()
{
    for (uint8_t kind = static_cast<uint8_t>(PairedDevice::ALL); kind <= static_cast<uint8_t>(PairedDevice::ACCESSORY); kind++) {
        this->query_paired_devices(static_cast<PairedDevice>(kind));
    }
}

// Wipes paired devices from the opener's memory; the clear's nibble is the PairedDevice minus one
template <typename Host>
void Secplus2Door<Host>::clear_paired_devices(PairedDevice kind)
{
    if (kind == PairedDevice::UNKNOWN) {
        return;
    }
    ESP_LOGW(TAG, "Clear paired devices of type: %s", LOG_STR_ARG(PairedDevice_to_string(kind)));
    const bool all = kind == PairedDevice::ALL;
    const uint8_t first = all ? static_cast<uint8_t>(PairedDevice::REMOTE) : static_cast<uint8_t>(kind);
    const uint8_t last = all ? static_cast<uint8_t>(PairedDevice::ACCESSORY) : static_cast<uint8_t>(kind);
    for (uint8_t clear = first; clear <= last; clear++) {
        this->queue_command(Command(CommandType::CLEAR_PAIRED_DEVICES, clear - 1));
    }
    this->query_status();
    if (all) {
        this->query_paired_devices();
    } else {
        this->query_paired_devices(kind);
    }
}

// LEARN with nibble 0 then 1, as the wall control's learn button sends it; the status shows the result
template <typename Host>
void Secplus2Door<Host>::activate_learn()
{
    this->queue_command(Command(CommandType::LEARN, 0));
    this->queue_command(Command(CommandType::LEARN, 1));
    this->query_status();
}

// LEARN twice with nibble 0
template <typename Host>
void Secplus2Door<Host>::inactivate_learn()
{
    this->queue_command(Command(CommandType::LEARN, 0));
    this->queue_command(Command(CommandType::LEARN, 0));
    this->query_status();
}

template <typename Host>
uint8_t Secplus2Door<Host>::sync_missing_values_()
{
    const auto* ratgdo = this->host_()->ratgdo_;
    static_assert(static_cast<uint8_t>(PairedDevice::ALL) == 0 && static_cast<uint8_t>(PairedDevice::REMOTE) == 1
            && static_cast<uint8_t>(PairedDevice::KEYPAD) == 2 && static_cast<uint8_t>(PairedDevice::WALL_CONTROL) == 3
            && static_cast<uint8_t>(PairedDevice::ACCESSORY) == 4,
        "the counts below are ALL through ACCESSORY in PairedDevice order");
    const uint8_t counts[] = { *ratgdo->paired_total, *ratgdo->paired_remotes, *ratgdo->paired_keypads,
        *ratgdo->paired_wall_controls, *ratgdo->paired_accessories };
    uint8_t missing = (*ratgdo->door_state == DoorState::UNKNOWN ? 1 : 0) | (*ratgdo->openings == 0 ? 2 : 0);
    for (uint8_t kind = 0; kind < sizeof(counts); kind++) {
        if (counts[kind] == PAIRED_DEVICES_UNKNOWN) {
            missing |= 4 << kind;
        }
    }
    return missing;
}

template <typename Host>
bool Secplus2Door<Host>::sync_pass()
{
    const uint8_t missing = this->sync_missing_values_();
    if (missing == 0) {
        return false;
    }
    if (this->sync_missing_ != SYNC_FIRST_PASS && (this->sync_missing_ & ~missing) == 0 && !this->sync_bumped_) {
        // Nothing answered since the last pass: the opener may be ignoring a code from before a
        // crash that lost the last saved one. Before these queries, so they go out with the new code
        ESP_LOGW(TAG, "No answer to sync, moving the rolling code on by %u", MAX_CODES_WITHOUT_FLASH_WRITE);
        this->host_()->increment_rolling_code_counter(MAX_CODES_WITHOUT_FLASH_WRITE);
        this->sync_bumped_ = true;
    }
    this->sync_missing_ = missing;
    // The queue spaces them, and a query still waiting at its tail is not queued twice
    if (missing & 1) {
        this->query_status();
    }
    if (missing & 2) {
        this->query_openings();
    }
    for (uint8_t kind = 0; kind <= static_cast<uint8_t>(PairedDevice::ACCESSORY); kind++) {
        if (missing & (4 << kind)) {
            this->query_paired_devices(static_cast<PairedDevice>(kind));
        }
    }
    return true;
}

// A door press: its release (byte1 0) is sent by transmit_queued(), never queued
inline bool is_door_press(const Command& cmd) { return cmd.type == CommandType::DOOR_ACTION && cmd.byte1 == 1; }

template <typename Host>
typename Secplus2Door<Host>::Kind Secplus2Door<Host>::kind_(const Command& cmd)
{
    static_assert(static_cast<uint8_t>(LightAction::TOGGLE) == static_cast<uint8_t>(DoorAction::TOGGLE)
            && static_cast<uint8_t>(LockAction::TOGGLE) == static_cast<uint8_t>(DoorAction::TOGGLE),
        "door, light and lock commands share the toggle nibble");
    switch (cmd.type) {
    case CommandType::GET_STATUS:
    case CommandType::GET_OPENINGS:
    case CommandType::GET_PAIRED_DEVICES:
        return Kind::QUERY;
    case CommandType::DOOR_ACTION:
    case CommandType::LIGHT:
    case CommandType::LOCK:
        return cmd.nibble == static_cast<uint8_t>(DoorAction::TOGGLE) ? Kind::TOGGLE : Kind::ABSOLUTE;
    default:
        return Kind::OTHER;
    }
}

template <typename Host>
template <typename Pred>
void Secplus2Door<Host>::erase_if_(Pred&& pred)
{
    this->queue_.resize(std::remove_if(this->queue_.begin(), this->queue_.end(), pred) - this->queue_.begin());
    if (!this->has_queued_packet()) {
        this->line_free_(); // nothing left to wait for the line
    }
}

template <typename Host>
void Secplus2Door<Host>::queue_command(const Command& cmd)
{
    ESP_LOGD(TAG, "Send command: %s, data: %02X.%02X.%02X", LOG_STR_ARG(CommandType_to_string(cmd.type)), cmd.byte2, cmd.byte1,
        cmd.nibble);
    const Kind kind = kind_(cmd);
    if (kind == Kind::QUERY) {
        // Only within the queries at the tail: a query behind another command (a light, a clear
        // of the paired devices) reads what that command changed
        for (auto it = this->queue_.rbegin(); it != this->queue_.rend() && kind_(it->cmd) == Kind::QUERY; ++it) {
            if (it->cmd == cmd) {
                return;
            }
        }
    } else if (kind == Kind::TOGGLE) {
        // A toggle undoes a queued toggle: neither goes out. Behind an absolute command it stays
        // queued, as it toggles from where that one leaves off
        auto last = std::find_if(this->queue_.rbegin(), this->queue_.rend(), [&cmd](const QueuedCommand& q) { return q.cmd.type == cmd.type; });
        if (last != this->queue_.rend() && kind_(last->cmd) == Kind::TOGGLE) {
            ESP_LOGD(TAG, "Toggle cancels queued toggle: %s", LOG_STR_ARG(CommandType_to_string(cmd.type)));
            const auto* target = &*last;
            this->erase_if_([target](const QueuedCommand& q) { return &q == target; });
            return;
        }
    } else if (kind == Kind::ABSOLUTE) {
        // Every queued command of its type is stale, toggles included
        this->erase_if_([&cmd](const QueuedCommand& q) {
            if (q.cmd.type != cmd.type) {
                return false;
            }
            ESP_LOGD(TAG, "Replacing queued command: %s", LOG_STR_ARG(CommandType_to_string(q.cmd.type)));
            return true;
        });
    }

    const bool door = cmd.type == CommandType::DOOR_ACTION;
    if (this->queue_.size() == COMMAND_QUEUE_SIZE) {
        // A door command drops the oldest other command to get in: a Stop is never lost
        auto oldest = std::find_if(this->queue_.begin(), this->queue_.end(), [](const QueuedCommand& q) { return q.cmd.type != CommandType::DOOR_ACTION; });
        if (!door || oldest == this->queue_.end()) {
            ESP_LOGW(TAG, "Command queue full, dropping command: %s", LOG_STR_ARG(CommandType_to_string(cmd.type)));
            return;
        }
        ESP_LOGW(TAG, "Command queue full, dropping command: %s", LOG_STR_ARG(CommandType_to_string(oldest->cmd.type)));
        const auto* target = &*oldest;
        this->erase_if_([target](const QueuedCommand& q) { return &q == target; });
    }
    this->queue_.push_back(QueuedCommand { cmd, static_cast<uint16_t>(millis()) });
    if (door) {
        // Ahead of every other kind, behind the door commands already queued
        const auto added = this->queue_.end() - 1;
        const auto first_other = std::find_if(this->queue_.begin(), added, [](const QueuedCommand& q) { return q.cmd.type != CommandType::DOOR_ACTION; });
        std::rotate(first_other, added, this->queue_.end());
    }
    this->transmit_queued();
}

template <typename Host>
bool Secplus2Door<Host>::cancel_queued_door_commands()
{
    const size_t before = this->queue_.size();
    this->erase_if_([](const QueuedCommand& q) { return q.cmd.type == CommandType::DOOR_ACTION; });
    if (this->queue_.size() == before) {
        return false;
    }
    ESP_LOGD(TAG, "Cancelled the door commands not yet sent");
    return true;
}

template <typename Host>
void Secplus2Door<Host>::drop_stale_()
{
    // A door, light or lock command that waited this long on a busy line is no longer what the
    // user wants: drop it rather than send it late. Queries still go out; a release always does.
    // queued_ms holds the low 16 bits of millis(): this runs on every failed attempt, so an action
    // is dropped long before the age wraps.
    const uint16_t now = static_cast<uint16_t>(millis());
    bool door = false;
    // The types whose absolute command was dropped: a toggle queued behind one toggled from the
    // state it set, so it goes too
    StaticVector<CommandType, 3> dropped;
    this->erase_if_([now, &door, &dropped](const QueuedCommand& q) {
        const Kind kind = kind_(q.cmd);
        if (kind != Kind::ABSOLUTE && kind != Kind::TOGGLE) {
            return false;
        }
        const bool after_dropped = std::find(dropped.begin(), dropped.end(), q.cmd.type) != dropped.end();
        if (!after_dropped && static_cast<uint16_t>(now - q.queued_ms) <= MAX_ACTION_WAIT_MS) {
            return false;
        }
        ESP_LOGW(TAG, "Line busy too long, dropping command: %s", LOG_STR_ARG(CommandType_to_string(q.cmd.type)));
        if (kind == Kind::ABSOLUTE && !after_dropped) {
            dropped.push_back(q.cmd.type);
        }
        door = door || q.cmd.type == CommandType::DOOR_ACTION;
        return true;
    });
    if (door) {
        this->host_()->ratgdo_->door_command_dropped();
    }
}

template <typename Host>
void Secplus2Door<Host>::line_busy_()
{
    const uint32_t now = millis();
    if (this->busy_since_ms_ == 0) {
        this->busy_since_ms_ = std::max<uint32_t>(now, 1);
        ESP_LOGD(TAG, "Collision detected, waiting to send packet");
    } else if (!this->busy_warned_ && now - this->busy_since_ms_ >= MAX_ACTION_WAIT_MS) {
        this->busy_warned_ = true;
        ESP_LOGW(TAG, "Line busy for 5s, not connected to GDO? Door, light and lock commands are dropped");
    }
}

template <typename Host>
void Secplus2Door<Host>::line_free_()
{
    this->busy_since_ms_ = 0;
    this->busy_warned_ = false;
}

template <typename Host>
bool Secplus2Door<Host>::transmit_queued()
{
    if (!this->has_queued_packet() || millis() - this->last_tx_ms_ < TX_MIN_GAP_MS) {
        return true;
    }
    // The release of a press goes out first, with the press's code: a sync can move the counter
    // in between
    const bool release = this->release_pending_;
    const Command cmd = release ? Command(CommandType::DOOR_ACTION, this->release_nibble_, 0, 1) : this->queue_[0].cmd;
    const uint32_t code = release ? this->release_code_ : this->host_()->rolling_code();
    if (!this->host_()->transmit_packet(cmd, code)) {
        this->line_busy_();
        this->drop_stale_();
        return false;
    }
    this->last_tx_ms_ = millis();
    if (release) {
        this->release_pending_ = false;
    } else {
        std::copy(this->queue_.begin() + 1, this->queue_.end(), this->queue_.begin());
        this->queue_.resize(this->queue_.size() - 1);
    }
    this->line_free_();
    if (is_door_press(cmd)) {
        // Its release goes next, one gap later, with the same code
        this->release_pending_ = true;
        this->release_nibble_ = cmd.nibble;
        this->release_code_ = code;
    } else {
        this->host_()->increment_rolling_code_counter(1);
    }
    return true;
}

template <typename Host>
void Secplus2Door<Host>::status_received(const Command& cmd)
{
    this->host_()->ratgdo_->received(to_DoorState(cmd.nibble, DoorState::UNKNOWN));
    this->host_()->ratgdo_->received(to_LightState((cmd.byte2 >> 1) & 1, LightState::UNKNOWN));
    this->host_()->ratgdo_->received(to_LockState((cmd.byte2 & 1), LockState::UNKNOWN));
    this->host_()->ratgdo_->received(to_ObstructionState((cmd.byte1 >> 6) & 1, ObstructionState::UNKNOWN));
    this->host_()->ratgdo_->received(to_LearnState((cmd.byte2 >> 5) & 1, LearnState::UNKNOWN));
}

} // namespace esphome::ratgdo::secplus2

#endif // RATGDO_SECPLUS2_DOOR_IMPL
