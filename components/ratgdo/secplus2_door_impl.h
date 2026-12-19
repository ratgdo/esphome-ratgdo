#pragma once

// Secplus2Door's definitions, included once by secplus2.cpp (the guard keeps them out of ESPHome's
// main.cpp), which supplies TAG. Host supplies transmit_packet() (false on a busy line), wake_loop(),
// loop_time(), rolling_code(), increment_rolling_code_counter() and ratgdo_.

#ifdef RATGDO_SECPLUS2_DOOR_IMPL

#include "secplus2_door.h"

#include <algorithm>
#include <cinttypes>

namespace esphome::ratgdo::secplus2 {

template <typename Host>
void Secplus2Door<Host>::door_action(DoorAction action, DoorIntent intent)
{
    if (action == DoorAction::UNKNOWN) {
        return;
    }
    this->queue_command(door_press(action), intent);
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
    // Four clears, the status and five counts; or one clear, the status and its count
    if (!this->fits_(kind == PairedDevice::ALL ? 10 : 3)) {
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
    if (!this->fits_(LEARN_PACKETS, true)) {
        return;
    }
    this->queue_command(Command(CommandType::LEARN, LEARN_NIBBLE_IDLE));
    this->queue_command(Command(CommandType::LEARN, LEARN_NIBBLE_ACTIVATE));
    this->query_status();
}

template <typename Host>
void Secplus2Door<Host>::inactivate_learn()
{
    if (!this->fits_(LEARN_PACKETS, true)) {
        return;
    }
    this->queue_command(Command(CommandType::LEARN, LEARN_NIBBLE_IDLE));
    this->queue_command(Command(CommandType::LEARN, LEARN_NIBBLE_IDLE));
    this->query_status();
}

// A sequence goes out whole or not at all: half a clear or a learn press leaves the opener half done
template <typename Host>
bool Secplus2Door<Host>::fits_(size_t packets, bool read_back)
{
    if (this->queue_.room() < packets) {
        ESP_LOGW(TAG, "Command queue too full for %u commands, not sending them", static_cast<unsigned>(packets));
        if (read_back) {
            // The Learn switch shows the state asked for: read the opener's back
            this->queue_command(CommandType::GET_STATUS, DoorIntent::UNKNOWN, true);
        }
        return false;
    }
    return true;
}

template <typename Host>
bool Secplus2Door<Host>::sync_pass()
{
    if (this->sync_flags_.sync_probe_unanswered && !this->sync_flags_.sync_code_jumped
        && ms_since(this->sync_probe_ms_, this->host_()->loop_time()) >= SYNC_ANSWER_WAIT_MS) {
        // After a crash the saved counter can be behind codes the opener accepted, and it then
        // ignores us: silence is that sign, so jump ahead once. An answering opener needs none
        ESP_LOGW(TAG, "No answer to the sync, moving the rolling code on by %u", MAX_CODES_WITHOUT_FLASH_WRITE);
        this->host_()->increment_rolling_code_counter(MAX_CODES_WITHOUT_FLASH_WRITE);
        this->sync_flags_.sync_code_jumped = true;
    }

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
    // &= rather than &&: && would stop at the first unknown count and skip the later queries
    synced &= this->sync_paired_(*ratgdo->paired_total, PairedDevice::ALL);
    synced &= this->sync_paired_(*ratgdo->paired_remotes, PairedDevice::REMOTE);
    synced &= this->sync_paired_(*ratgdo->paired_keypads, PairedDevice::KEYPAD);
    synced &= this->sync_paired_(*ratgdo->paired_wall_controls, PairedDevice::WALL_CONTROL);
    synced &= this->sync_paired_(*ratgdo->paired_accessories, PairedDevice::ACCESSORY);
    return !synced;
}

template <typename Host>
bool Secplus2Door<Host>::sync_paired_(uint8_t count, PairedDevice kind)
{
    if (count != PAIRED_DEVICES_UNKNOWN) {
        return true;
    }
    this->query_paired_devices(kind);
    return false;
}

template <typename Host>
void Secplus2Door<Host>::apply_(uint8_t change)
{
    if (change & CommandQueue::DOOR_REPLACED) {
        this->host_()->ratgdo_->door_command_replaced(); // the newer command set the direction
    }
    if (change & CommandQueue::DOOR_DROPPED) {
        this->host_()->ratgdo_->door_command_dropped();
    }
    if (change & CommandQueue::READ_BACK) {
        // The state shown may not be the opener's; merges with a queued one
        this->queue_command(CommandType::GET_STATUS, DoorIntent::UNKNOWN, true);
    }
    if (!this->has_queued_packet()) {
        this->line_free_(); // nothing left to wait for the line
    }
}

template <typename Host>
void Secplus2Door<Host>::queue_command(const Command& cmd, DoorIntent intent, bool read_back)
{
    ESP_LOGD(TAG, "Send command: %s, data: %02X.%02X.%02X", LOG_STR_ARG(CommandType_to_string(cmd.type)), cmd.byte2, cmd.byte1,
        cmd.nibble);
    const uint32_t now = this->host_()->loop_time();
    const bool was_idle = !this->has_queued_packet();
    this->apply_(this->queue_.add(cmd, intent, read_back));
    if (cmd.type == CommandType::DOOR_ACTION) {
        this->doors_queued_ms_ = now; // the last command wins: its age counts from the latest press
    } else if (cmd.type == CommandType::LOCK) {
        this->locks_queued_ms_ = now;
        this->lock_queued_ = true;
    }
    if (was_idle) {
        // Only loop() sends: wake it rather than wait a loop interval
        this->host_()->wake_loop();
    }
}

template <typename Host>
bool Secplus2Door<Host>::cancel_queued_door_commands()
{
    const uint8_t change = this->queue_.cancel_doors();
    this->apply_(change);
    return change != 0;
}

template <typename Host>
void Secplus2Door<Host>::line_busy_(uint32_t now)
{
    if (!this->line_.busy_now) {
        this->line_.busy_now = true;
        this->line_.busy_since_ms = now;
        ESP_LOGD(TAG, "Collision detected, waiting to send packet");
    } else if (!this->line_.warned && now - this->line_.busy_since_ms >= LINE_BUSY_WARN_MS) {
        this->line_.warned = true;
        ESP_LOGW(TAG, "Line busy for %us, not connected to GDO?", static_cast<unsigned>(LINE_BUSY_WARN_MS / 1000));
    }
}

template <typename Host>
void Secplus2Door<Host>::line_free_()
{
    this->line_.busy_now = false;
    this->line_.warned = false;
}

template <typename Host>
bool Secplus2Door<Host>::transmit_queued(uint32_t now)
{
    if (ms_since(this->last_tx_ms_, now) < TX_MIN_GAP_MS) {
        return true;
    }
    if (!this->press_.release_pending && this->queue_.front().toggle_closes()
        && *this->host_()->ratgdo_->door_state == DoorState::CLOSED) {
        // A TOGGLE sent for a Close would open a door that closed while it waited
        ESP_LOGD(TAG, "Door closed, not sending its TOGGLE");
        this->queue_.pop_front();
        this->apply_(CommandQueue::DOOR_DROPPED);
        return true;
    }
    if (!this->press_.release_pending && this->queue_.front().is_door()
        && ms_since(this->doors_queued_ms_, now) > DOOR_MAX_WAIT_MS) {
        // A busy line must not move the door long after the button was pressed; a Stop still goes
        const uint8_t change = this->queue_.drop_late_doors();
        if (change != 0) {
            this->apply_(change);
            return true;
        }
    }
    if (this->lock_queued_ && ms_since(this->locks_queued_ms_, now) > DOOR_MAX_WAIT_MS) {
        // An unlock long after it was asked for is not wanted either; the light waits
        this->lock_queued_ = false;
        const uint8_t change = this->queue_.drop_late_locks();
        if (change != 0) {
            this->apply_(change);
            return true;
        }
    }
    // The release keeps the press's code: a sync can move the counter in between
    Command cmd;
    uint32_t code;
    DoorIntent intent = DoorIntent::UNKNOWN;
    if (this->press_.release_pending) {
        cmd = door_release(this->press_.nibble);
        code = this->press_.code;
    } else {
        cmd = this->queue_.front().command();
        intent = this->queue_.front().intent();
        code = this->host_()->rolling_code();
    }
    if (!this->host_()->transmit_packet(cmd, code)) {
        this->line_busy_(now);
        return false;
    }
    this->last_tx_ms_ = now;
    this->line_free_();
    const bool query = cmd.type == CommandType::GET_STATUS || cmd.type == CommandType::GET_OPENINGS
        || cmd.type == CommandType::GET_PAIRED_DEVICES;
    if (query && !this->sync_flags_.sync_probe_unanswered) {
        // A sync counts as unanswered only once a query went out and its answer is overdue
        this->sync_flags_.sync_probe_unanswered = true;
        this->sync_probe_ms_ = now;
    }
    if (this->press_.release_pending) {
        this->press_.release_pending = false;
    } else {
        this->queue_.pop_front();
    }
    if (is_door_press(cmd)) {
        this->press_.release_pending = true;
        this->press_.nibble = cmd.nibble;
        this->press_.code = code;
        this->host_()->ratgdo_->door_press_sent(static_cast<DoorAction>(cmd.nibble), intent);
    } else {
        this->host_()->increment_rolling_code_counter(1);
    }
    return false;
}

template <typename Host>
void Secplus2Door<Host>::status_received(const Command& cmd)
{
    this->sync_reply_received(); // asked for or not, the opener is listening
    const DoorState door_state = to_DoorState(cmd.nibble, DoorState::UNKNOWN);
    this->host_()->ratgdo_->received(door_state);
    this->host_()->ratgdo_->received(to_LightState((cmd.byte2 >> 1) & 1, LightState::UNKNOWN));
    this->host_()->ratgdo_->received(to_LockState((cmd.byte2 & 1), LockState::UNKNOWN));
    this->host_()->ratgdo_->received(to_ObstructionState((cmd.byte1 >> 6) & 1, ObstructionState::UNKNOWN));
    this->host_()->ratgdo_->received(to_LearnState((cmd.byte2 >> 5) & 1, LearnState::UNKNOWN));
}

} // namespace esphome::ratgdo::secplus2

#endif // RATGDO_SECPLUS2_DOOR_IMPL
