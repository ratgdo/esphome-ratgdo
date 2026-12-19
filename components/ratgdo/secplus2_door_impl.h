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
void Secplus2Door<Host>::door_action(DoorAction action, bool toggle_closes)
{
    if (action == DoorAction::UNKNOWN) {
        return;
    }
    // Only the press is queued; transmit_queued() sends its release right after it
    this->queue_command(door_press(action), toggle_closes);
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
    this->query_paired_devices(PairedDevice::ALL);
    this->query_paired_devices(PairedDevice::REMOTE);
    this->query_paired_devices(PairedDevice::KEYPAD);
    this->query_paired_devices(PairedDevice::WALL_CONTROL);
    this->query_paired_devices(PairedDevice::ACCESSORY);
}

// Wipes paired devices from the opener's memory, then reads back the status and the counts
template <typename Host>
void Secplus2Door<Host>::clear_paired_devices(PairedDevice kind)
{
    if (kind == PairedDevice::UNKNOWN) {
        return;
    }
    ESP_LOGW(TAG, "Clear paired devices of type: %s", LOG_STR_ARG(PairedDevice_to_string(kind)));
    if (kind == PairedDevice::ALL) {
        // The opener has no clear for all of them: one clear per kind
        this->queue_command(clear_paired_command(PairedDevice::REMOTE));
        this->queue_command(clear_paired_command(PairedDevice::KEYPAD));
        this->queue_command(clear_paired_command(PairedDevice::WALL_CONTROL));
        this->queue_command(clear_paired_command(PairedDevice::ACCESSORY));
        this->query_status();
        this->query_paired_devices();
    } else {
        this->queue_command(clear_paired_command(kind));
        this->query_status();
        this->query_paired_devices(kind);
    }
}

// Sent as the wall control's learn button sends them; the status shows whether learn is on
template <typename Host>
void Secplus2Door<Host>::activate_learn()
{
    this->queue_command(Command(CommandType::LEARN, LEARN_NIBBLE_IDLE));
    this->queue_command(Command(CommandType::LEARN, LEARN_NIBBLE_ACTIVATE));
    this->query_status();
}

template <typename Host>
void Secplus2Door<Host>::inactivate_learn()
{
    this->queue_command(Command(CommandType::LEARN, LEARN_NIBBLE_IDLE));
    this->queue_command(Command(CommandType::LEARN, LEARN_NIBBLE_IDLE));
    this->query_status();
}

template <typename Host>
bool Secplus2Door<Host>::sync_pass()
{
    if (!this->boot_code_moved_on_) {
        // Do not remove this, and do not make it depend on whether the opener answers.
        //
        // The rolling code counter is saved to flash only now and then, not after every packet, to
        // spare the flash. After a crash, power loss or reset, the saved value can be behind the
        // last code the opener accepted, and the opener ignores a code it has already seen: the
        // board could not control the door until the counter caught up. So every boot moves the
        // counter on by MAX_CODES_WITHOUT_FLASH_WRITE, as many codes as can go unsaved, before
        // the first sync query. The opener can answer queries while it ignores commands with an
        // old code, so answers to the sync do not prove the code is good.
        ESP_LOGD(TAG, "Moving the rolling code on by %u, past codes sent but not saved before a restart", MAX_CODES_WITHOUT_FLASH_WRITE);
        this->host_()->increment_rolling_code_counter(MAX_CODES_WITHOUT_FLASH_WRITE);
        this->boot_code_moved_on_ = true;
    }

    // A query for every value still unknown. The queue spaces them, and does not queue a query
    // again while the same one still waits at its tail
    const auto* ratgdo = this->host_()->ratgdo_;
    bool synced = true;
    if (*ratgdo->door_state == DoorState::UNKNOWN) {
        this->query_status();
        synced = false;
    }
    if (*ratgdo->openings == 0) {
        this->query_openings();
        synced = false;
    }
    if (*ratgdo->paired_total == PAIRED_DEVICES_UNKNOWN) {
        this->query_paired_devices(PairedDevice::ALL);
        synced = false;
    }
    if (*ratgdo->paired_remotes == PAIRED_DEVICES_UNKNOWN) {
        this->query_paired_devices(PairedDevice::REMOTE);
        synced = false;
    }
    if (*ratgdo->paired_keypads == PAIRED_DEVICES_UNKNOWN) {
        this->query_paired_devices(PairedDevice::KEYPAD);
        synced = false;
    }
    if (*ratgdo->paired_wall_controls == PAIRED_DEVICES_UNKNOWN) {
        this->query_paired_devices(PairedDevice::WALL_CONTROL);
        synced = false;
    }
    if (*ratgdo->paired_accessories == PAIRED_DEVICES_UNKNOWN) {
        this->query_paired_devices(PairedDevice::ACCESSORY);
        synced = false;
    }
    return !synced;
}

template <typename Host>
void Secplus2Door<Host>::log_removed_(Removal why, const Command& cmd)
{
    const char* name = LOG_STR_ARG(CommandType_to_string(cmd.type));
    switch (why) {
    case Removal::REPLACED:
        ESP_LOGD(TAG, "Replacing queued command: %s", name);
        break;
    case Removal::TOGGLED_BACK:
        ESP_LOGD(TAG, "Toggle cancels queued toggle: %s", name);
        break;
    case Removal::CANCELLED:
        ESP_LOGD(TAG, "Cancelled queued command: %s", name);
        break;
    case Removal::QUEUE_FULL:
        ESP_LOGW(TAG, "Command queue full, dropping command: %s", name);
        break;
    case Removal::WAITED_TOO_LONG:
        ESP_LOGW(TAG, "Line busy too long, dropping command: %s", name);
        break;
    }
}

template <typename Host>
bool Secplus2Door<Host>::remove_marked_(Removal why)
{
    // A toggle queued behind a removed absolute command of its type toggles from the state that
    // one would have set, so it goes too
    bool door_absolute_removed = false;
    bool light_absolute_removed = false;
    bool lock_absolute_removed = false;
    bool door_removed = false;
    bool light_or_lock_removed = false;
    auto* kept = std::remove_if(this->queue_.begin(), this->queue_.end(), [&](const QueuedCommand& q) {
        const Kind kind = q.kind();
        bool& absolute_removed = is_door_(q.cmd) ? door_absolute_removed
            : q.cmd.type == CommandType::LIGHT   ? light_absolute_removed
                                                 : lock_absolute_removed;
        const bool behind_removed = kind == Kind::TOGGLE && absolute_removed;
        if (!q.marked && !behind_removed) {
            return false;
        }
        this->log_removed_(why, q.cmd);
        if (kind == Kind::ABSOLUTE) {
            absolute_removed = true;
        }
        door_removed = door_removed || is_door_(q.cmd);
        light_or_lock_removed = light_or_lock_removed || q.cmd.type == CommandType::LIGHT || q.cmd.type == CommandType::LOCK;
        return true;
    });
    this->queue_.resize(kept - this->queue_.begin());
    if (!this->has_queued_packet()) {
        this->line_free_(); // nothing left to wait for the line
    }

    if (door_removed) {
        // What DoorControl timed from the door command, such as a move to a position's STOP, is
        // called off. A replacement leaves the direction the new command set
        if (why == Removal::REPLACED) {
            this->host_()->ratgdo_->door_command_replaced();
        } else {
            this->host_()->ratgdo_->door_command_dropped();
        }
    }
    return light_or_lock_removed;
}

template <typename Host>
void Secplus2Door<Host>::queue_command(const Command& cmd, bool toggle_closes)
{
    ESP_LOGD(TAG, "Send command: %s, data: %02X.%02X.%02X", LOG_STR_ARG(CommandType_to_string(cmd.type)), cmd.byte2, cmd.byte1,
        cmd.nibble);
    const uint32_t now = millis();
    if (this->repeats_sent_press_(cmd, toggle_closes, now)) {
        // A second press of the same button before the door has reported the first: the door
        // state DoorControl went by is from before that press, so this one would move it twice
        ESP_LOGD(TAG, "Door command already sent, waiting for the door to report it");
        return;
    }
    this->add_(QueuedCommand { cmd, short_ms(now), toggle_closes, false });
    this->transmit_queued(now);
}

template <typename Host>
bool Secplus2Door<Host>::repeats_sent_press_(const Command& cmd, bool toggle_closes, uint32_t now) const
{
    // A user's toggle is never a repeat: two of them mean start then stop
    const bool user_toggle = cmd.nibble == TOGGLE_NIBBLE && !toggle_closes;
    return is_door_press(cmd) && !user_toggle && this->sent_press_unanswered_ && cmd.nibble == this->sent_press_nibble_
        && toggle_closes == this->sent_press_toggle_closes_ && now - this->sent_press_ms_ < DOOR_REPORT_WAIT_MS;
}

template <typename Host>
void Secplus2Door<Host>::add_(const QueuedCommand& added)
{
    const Command& cmd = added.cmd;
    const Kind kind = added.kind();
    if (kind == Kind::QUERY) {
        // Only within the queries at the tail: a query behind another command (a light, a clear
        // of the paired devices) reads what that command changed
        for (auto it = this->queue_.rbegin(); it != this->queue_.rend() && it->kind() == Kind::QUERY; ++it) {
            if (it->cmd == cmd) {
                return;
            }
        }
    } else if (kind == Kind::TOGGLE) {
        // A toggle undoes a queued toggle: neither goes out. Behind an absolute command it stays
        // queued, as it toggles from where that one leaves off
        auto last = std::find_if(this->queue_.rbegin(), this->queue_.rend(), [&cmd](const QueuedCommand& q) { return q.cmd.type == cmd.type; });
        if (last != this->queue_.rend() && last->kind() == Kind::TOGGLE) {
            last->marked = true;
            this->remove_marked_(Removal::TOGGLED_BACK);
            return;
        }
    } else if (kind == Kind::ABSOLUTE) {
        // Every queued command of its type is stale, toggles included
        for (auto& q : this->queue_) {
            q.marked = q.cmd.type == cmd.type;
        }
        this->remove_marked_(Removal::REPLACED);
    }

    bool light_or_lock_dropped = false;
    if (this->queue_.size() == COMMAND_QUEUE_SIZE) {
        // A door command makes room by dropping the oldest other command: a Stop is never lost.
        // Anything else is dropped itself
        QueuedCommand* oldest_other = std::find_if(this->queue_.begin(), this->queue_.end(), [](const QueuedCommand& q) { return !is_door_(q.cmd); });
        if (!is_door_(cmd) || oldest_other == this->queue_.end()) {
            this->log_removed_(Removal::QUEUE_FULL, cmd);
            return;
        }
        oldest_other->marked = true;
        light_or_lock_dropped = this->remove_marked_(Removal::QUEUE_FULL);
    }
    this->queue_.push_back(added);
    if (is_door_(cmd)) {
        // Ahead of every other kind, behind the door commands already queued
        auto* pushed = this->queue_.end() - 1;
        auto* first_other = std::find_if(this->queue_.begin(), pushed, [](const QueuedCommand& q) { return !is_door_(q.cmd); });
        std::rotate(first_other, pushed, this->queue_.end());
    }
    if (light_or_lock_dropped) {
        this->refresh_status_(added.queued_ms);
    }
}

// The light and lock states were set as if a dropped command went out: read them back
template <typename Host>
void Secplus2Door<Host>::refresh_status_(uint16_t queued_ms)
{
    this->add_(QueuedCommand { CommandType::GET_STATUS, queued_ms, false, false });
}

template <typename Host>
bool Secplus2Door<Host>::cancel_queued_door_commands()
{
    const size_t before = this->queue_.size();
    for (auto& q : this->queue_) {
        q.marked = is_door_(q.cmd);
    }
    this->remove_marked_(Removal::CANCELLED);
    return this->queue_.size() != before;
}

template <typename Host>
void Secplus2Door<Host>::drop_stale_(uint32_t now)
{
    // A door, light or lock command that waited this long is no longer what the user wants: drop
    // it rather than send it late. Queries and other commands still go out; a release always does
    const uint16_t now_short = short_ms(now);
    for (auto& q : this->queue_) {
        const Kind kind = q.kind();
        q.marked = (kind == Kind::ABSOLUTE || kind == Kind::TOGGLE) && short_ms_since(q.queued_ms, now_short) > MAX_ACTION_WAIT_MS;
    }
    const bool light_or_lock_dropped = this->remove_marked_(Removal::WAITED_TOO_LONG);
    if (light_or_lock_dropped) {
        this->refresh_status_(now_short);
    }
}

template <typename Host>
void Secplus2Door<Host>::line_busy_(uint32_t now)
{
    if (!this->line_busy_now_) {
        this->line_busy_now_ = true;
        this->busy_since_ms_ = now;
        ESP_LOGD(TAG, "Collision detected, waiting to send packet");
    } else if (!this->busy_warned_ && now - this->busy_since_ms_ >= MAX_ACTION_WAIT_MS) {
        this->busy_warned_ = true;
        ESP_LOGW(TAG, "Line busy for 5s, not connected to GDO? Door, light and lock commands are dropped");
    }
}

template <typename Host>
void Secplus2Door<Host>::line_free_()
{
    this->line_busy_now_ = false;
    this->busy_warned_ = false;
}

template <typename Host>
bool Secplus2Door<Host>::transmit_queued(uint32_t now)
{
    if (!this->has_queued_packet() || now - this->last_tx_ms_ < TX_MIN_GAP_MS) {
        return true;
    }
    // A command that waited too long never goes out, whether the line was busy or the queue long
    this->drop_stale_(now);
    if (!this->has_queued_packet()) {
        return true;
    }
    // The release of a press goes out first, with the press's code: a sync can move the counter
    // in between. Anything else takes the current code
    Command cmd;
    uint32_t code;
    bool toggle_closes = false;
    if (this->release_pending_) {
        cmd = door_release(this->release_nibble_);
        code = this->release_code_;
    } else {
        cmd = this->queue_[0].cmd;
        toggle_closes = this->queue_[0].toggle_closes;
        code = this->host_()->rolling_code();
    }
    if (!this->host_()->transmit_packet(cmd, code)) {
        this->line_busy_(now);
        return false;
    }
    this->last_tx_ms_ = now;
    this->line_free_();
    if (this->release_pending_) {
        this->release_pending_ = false;
    } else {
        std::move(this->queue_.begin() + 1, this->queue_.end(), this->queue_.begin());
        this->queue_.resize(this->queue_.size() - 1);
    }
    if (is_door_press(cmd)) {
        // Its release goes next, one gap later, with the same code
        this->release_pending_ = true;
        this->release_nibble_ = cmd.nibble;
        this->release_code_ = code;
        this->sent_press_unanswered_ = true;
        this->sent_press_nibble_ = cmd.nibble;
        this->sent_press_toggle_closes_ = toggle_closes;
        this->sent_press_ms_ = now;
    } else {
        this->host_()->increment_rolling_code_counter(1);
    }
    return true;
}

template <typename Host>
void Secplus2Door<Host>::status_received(const Command& cmd)
{
    this->sent_press_unanswered_ = false; // the door state now includes the last press
    this->host_()->ratgdo_->received(to_DoorState(cmd.nibble, DoorState::UNKNOWN));
    this->host_()->ratgdo_->received(to_LightState((cmd.byte2 >> 1) & 1, LightState::UNKNOWN));
    this->host_()->ratgdo_->received(to_LockState((cmd.byte2 & 1), LockState::UNKNOWN));
    this->host_()->ratgdo_->received(to_ObstructionState((cmd.byte1 >> 6) & 1, ObstructionState::UNKNOWN));
    this->host_()->ratgdo_->received(to_LearnState((cmd.byte2 >> 5) & 1, LearnState::UNKNOWN));
}

} // namespace esphome::ratgdo::secplus2

#endif // RATGDO_SECPLUS2_DOOR_IMPL
