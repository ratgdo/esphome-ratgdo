#pragma once

// Definitions for Secplus2Door (secplus2_door.h). secplus2.cpp defines RATGDO_SECPLUS2_DOOR_IMPL and
// includes this once; the guard keeps it out of the main.cpp ESPHome generates, which includes every
// header in the component. The including file supplies TAG and the ESP_LOG macros. Host supplies
// send_command(Command), transmit_packet(const Command&, uint32_t code) (false on a busy line),
// rolling_code(), increment_rolling_code_counter(), query_status(), query_openings(),
// query_paired_devices(kind)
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
// Commands that change the opener's state as the user asked: a newer one makes a queued one of
// the same type stale, and one that waits too long is dropped rather than sent late
inline bool is_action(CommandType type)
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
        const QueuedCommand entry = this->queue_.front();
        this->queue_.pop();
        if (keep(entry, i)) {
            this->queue_.push(entry);
        }
    }
}

template <typename Host>
void Secplus2Door<Host>::queue_command(const Command& cmd)
{
    if (is_query(cmd.type)) {
        // Only within the queries at the tail: a query behind another command (a light, a clear
        // of the paired devices) reads what that command changed
        bool queued = false;
        for (const QueuedCommand& entry : this->queue_) {
            const Command& q = entry.cmd;
            if (!is_query(q.type)) {
                queued = false;
            } else if (q.type == cmd.type && q.nibble == cmd.nibble && q.byte1 == cmd.byte1 && q.byte2 == cmd.byte2) {
                queued = true;
            }
        }
        if (queued) {
            return;
        }
    } else if (is_action(cmd.type) && cmd.nibble == TOGGLE_NIBBLE) {
        // A toggle undoes a queued toggle: neither goes out. Behind an absolute command
        // (OPEN, ON, LOCK, ...) it stays queued, as it toggles from where that one leaves off.
        uint8_t last = COMMAND_QUEUE_SIZE;
        bool last_is_toggle = false;
        uint8_t i = 0;
        for (const QueuedCommand& q : this->queue_) {
            if (q.cmd.type == cmd.type) {
                last = i;
                last_is_toggle = q.cmd.nibble == TOGGLE_NIBBLE;
            }
            i++;
        }
        if (last_is_toggle) {
            ESP_LOGD(TAG, "Toggle cancels queued toggle: %s", LOG_STR_ARG(CommandType_to_string(cmd.type)));
            this->filter_queue_([last](const QueuedCommand&, uint8_t index) { return index != last; });
            return;
        }
    } else if (is_action(cmd.type)) {
        // An absolute command makes every queued command of its type stale, toggles included
        this->filter_queue_([&cmd](const QueuedCommand& q, uint8_t) { return q.cmd.type != cmd.type; });
    }

    const QueuedCommand entry { cmd, static_cast<uint16_t>(millis()) };
    if (cmd.type == CommandType::DOOR_ACTION) {
        this->queue_door_command_(entry);
    } else if (!this->queue_.push(entry)) {
        ESP_LOGW(TAG, "Command queue full, dropping command: %s", LOG_STR_ARG(CommandType_to_string(cmd.type)));
        return;
    }
    this->transmit_queued();
}

template <typename Host>
void Secplus2Door<Host>::queue_door_command_(const QueuedCommand& entry)
{
    // A door command goes ahead of every other kind, behind the door commands already queued (at
    // most an absolute one and a toggle), so it is not delayed by queries, light or lock. A full
    // queue drops its oldest other command for it: a Stop is never lost.
    QueuedCommand entries[COMMAND_QUEUE_SIZE];
    const uint8_t count = this->queue_.size();
    for (uint8_t i = 0; i < count; i++) {
        entries[i] = this->queue_.front();
        this->queue_.pop();
    }
    uint8_t doors = 0;
    while (doors < count && entries[doors].cmd.type == CommandType::DOOR_ACTION) {
        this->queue_.push(entries[doors++]);
    }
    this->queue_.push(entry);
    uint8_t i = doors;
    if (count == COMMAND_QUEUE_SIZE && i < count) {
        ESP_LOGW(TAG, "Command queue full, dropping command: %s", LOG_STR_ARG(CommandType_to_string(entries[i].cmd.type)));
        i++;
    }
    for (; i < count; i++) {
        this->queue_.push(entries[i]);
    }
}

template <typename Host>
bool Secplus2Door<Host>::cancel_queued_door_commands()
{
    const uint8_t before = this->queue_.size();
    this->filter_queue_([](const QueuedCommand& q, uint8_t) { return q.cmd.type != CommandType::DOOR_ACTION; });
    if (this->queue_.size() == before) {
        return false;
    }
    ESP_LOGD(TAG, "Stop cancels the door commands not yet sent");
    return true;
}

template <typename Host>
void Secplus2Door<Host>::drop_stale_()
{
    // A door, light or lock command that waited this long on a busy line is no longer what the
    // user wants now: drop it rather than send it late. Queries still go out; a release always
    // does. queued_ms holds the low 16 bits of millis(): an action is dropped long before that
    // wraps, as this runs on every loop() pass while anything is queued.
    const uint16_t now = static_cast<uint16_t>(millis());
    const auto stale = [now](const QueuedCommand& q) {
        return is_action(q.cmd.type) && static_cast<uint16_t>(now - q.queued_ms) > MAX_ACTION_WAIT_MS;
    };
    bool any = false;
    for (const QueuedCommand& q : this->queue_) {
        any = any || stale(q);
    }
    if (!any) {
        return;
    }
    this->filter_queue_([&stale](const QueuedCommand& q, uint8_t) {
        if (!stale(q)) {
            return true;
        }
        ESP_LOGW(TAG, "Line busy too long, dropping command: %s", LOG_STR_ARG(CommandType_to_string(q.cmd.type)));
        return false;
    });
}

template <typename Host>
bool Secplus2Door<Host>::transmit_queued()
{
    this->drop_stale_();
    // One packet at a time, at least TX_MIN_GAP_MS after the last one went out
    if (millis() - this->last_tx_ms_ < TX_MIN_GAP_MS) {
        return true;
    }
    if (this->release_ == ReleaseState::DUE) {
        // The press's code, saved when it went out: a sync can move the counter in between
        if (!this->host_()->transmit_packet(Command(CommandType::DOOR_ACTION, this->release_nibble_, 0, 1), this->release_code_)) {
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
    const Command cmd = this->queue_.front().cmd;
    const uint32_t code = this->host_()->rolling_code();
    if (!this->host_()->transmit_packet(cmd, code)) {
        return false;
    }
    this->last_tx_ms_ = millis();
    this->queue_.pop();
    if (is_door_press(cmd)) {
        this->release_ = ReleaseState::WAITING;
        this->release_nibble_ = cmd.nibble;
        this->release_code_ = code;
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
    this->host_()->ratgdo_->received(to_ObstructionState((cmd.byte1 >> 6) & 1, ObstructionState::UNKNOWN));
    this->host_()->ratgdo_->received(to_LearnState((cmd.byte2 >> 5) & 1, LearnState::UNKNOWN));
}

} // namespace esphome::ratgdo::secplus2

#endif // RATGDO_SECPLUS2_DOOR_IMPL
