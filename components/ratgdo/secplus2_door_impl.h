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
void Secplus2Door<Host>::door_action(DoorAction action, bool toggle_closes)
{
    if (action == DoorAction::UNKNOWN) {
        return;
    }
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
    if (!this->fits_(LEARN_PACKETS)) {
        return;
    }
    this->queue_command(Command(CommandType::LEARN, LEARN_NIBBLE_IDLE));
    this->queue_command(Command(CommandType::LEARN, LEARN_NIBBLE_ACTIVATE));
    this->query_status();
}

template <typename Host>
void Secplus2Door<Host>::inactivate_learn()
{
    if (!this->fits_(LEARN_PACKETS)) {
        return;
    }
    this->queue_command(Command(CommandType::LEARN, LEARN_NIBBLE_IDLE));
    this->queue_command(Command(CommandType::LEARN, LEARN_NIBBLE_IDLE));
    this->query_status();
}

// A sequence goes out whole or not at all: half a clear or a learn press leaves the opener half done
template <typename Host>
bool Secplus2Door<Host>::fits_(size_t packets)
{
    if (this->queue_.room() < packets) {
        ESP_LOGW(TAG, "Command queue too full for %u commands, not sending them", static_cast<unsigned>(packets));
        return false;
    }
    return true;
}

template <typename Host>
bool Secplus2Door<Host>::sync_pass()
{
    if (this->sync_flags_.sync_probe_unanswered && !this->sync_flags_.sync_code_jumped
        && ms_since(this->sync_probe_ms_, this->host_()->loop_time()) >= PRESS_ANSWER_WAIT_MS) {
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
        this->query_status(); // the state shown may not be the opener's; merges with a queued one
    }
    if (!this->has_queued_packet()) {
        this->line_free_(); // nothing left to wait for the line
    }
}

template <typename Host>
void Secplus2Door<Host>::queue_command(const Command& cmd, bool toggle_closes)
{
    ESP_LOGD(TAG, "Send command: %s, data: %02X.%02X.%02X", LOG_STR_ARG(CommandType_to_string(cmd.type)), cmd.byte2, cmd.byte1,
        cmd.nibble);
    const uint32_t now = this->host_()->loop_time();
    if (this->repeats_sent_press_(cmd, toggle_closes, now)) {
        // DoorControl decided on a state from before the first press: sending it again would move
        // the door twice. It still replaces the door commands queued since
        this->apply_(this->queue_.replace(cmd.type));
        ESP_LOGI(TAG, "Door command already sent");
        return;
    }
    const bool was_idle = !this->has_queued_packet();
    const bool doors_queued = !this->queue_.empty() && this->queue_.front().is_door();
    this->apply_(this->queue_.add(cmd, toggle_closes));
    if (cmd.type == CommandType::DOOR_ACTION && !doors_queued) {
        this->doors_queued_ms_ = now; // door commands sit at the front, so the oldest is timed
    }
    if (was_idle) {
        // Only loop() sends: wake it rather than wait a loop interval
        this->host_()->wake_loop();
    }
}

template <typename Host>
bool Secplus2Door<Host>::door_press_unanswered() const
{
    return this->press_.unanswered && ms_since(this->press_.ms, this->host_()->loop_time()) < PRESS_ANSWER_WAIT_MS;
}

template <typename Host>
DoorState Secplus2Door<Host>::door_press_in_flight() const
{
    if (!this->door_press_unanswered()) {
        return DoorState::UNKNOWN;
    }
    const DoorState before = this->press_.door_state;
    switch (static_cast<DoorAction>(this->press_.nibble)) {
    case DoorAction::OPEN:
        return before == DoorState::OPEN ? DoorState::UNKNOWN : DoorState::OPENING;
    case DoorAction::CLOSE:
        return before == DoorState::CLOSED ? DoorState::UNKNOWN : DoorState::CLOSING;
    case DoorAction::TOGGLE:
        if (this->press_.toggle_closes || before == DoorState::OPEN) {
            return DoorState::CLOSING;
        }
        return before == DoorState::CLOSED ? DoorState::OPENING : DoorState::UNKNOWN;
    default:
        return DoorState::UNKNOWN;
    }
}

template <typename Host>
bool Secplus2Door<Host>::repeats_sent_press_(const Command& cmd, bool toggle_closes, uint32_t now) const
{
    // A user's toggle is never a repeat: two of them mean start then stop
    const bool user_toggle = cmd.nibble == TOGGLE_NIBBLE && !toggle_closes;
    return is_door_press(cmd) && !user_toggle && this->press_.unanswered && cmd.nibble == this->press_.nibble
        && toggle_closes == this->press_.toggle_closes && ms_since(this->press_.ms, now) < DOOR_REPORT_WAIT_MS;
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
        ESP_LOGW(TAG, "Line busy for 5s, not connected to GDO?");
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
    if (!this->has_queued_packet() || ms_since(this->last_tx_ms_, now) < TX_MIN_GAP_MS) {
        return true;
    }
    if (!this->press_.release_pending && this->queue_.front().toggle_closes
        && *this->host_()->ratgdo_->door_state == DoorState::CLOSED) {
        // A TOGGLE sent for a Close would open a door that closed while it waited
        ESP_LOGD(TAG, "Door closed, not sending its TOGGLE");
        this->queue_.pop_front();
        this->apply_(CommandQueue::DOOR_DROPPED);
        return true;
    }
    if (!this->press_.release_pending && this->queue_.front().is_door()
        && ms_since(this->doors_queued_ms_, now) > DOOR_MAX_WAIT_MS) {
        // A busy line must not move the door long after the button was pressed
        ESP_LOGW(TAG, "Dropping door commands: waited too long");
        this->apply_(this->queue_.cancel_doors());
        return true;
    }
    // The release keeps the press's code: a sync can move the counter in between
    Command cmd;
    uint32_t code;
    bool toggle_closes = false;
    if (this->press_.release_pending) {
        cmd = door_release(this->press_.nibble);
        code = this->press_.code;
    } else {
        cmd = this->queue_.front().command();
        toggle_closes = this->queue_.front().toggle_closes;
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
        this->press_.unanswered = true;
        this->press_.door_state = *this->host_()->ratgdo_->door_state;
        this->press_.toggle_closes = toggle_closes;
        this->press_.ms = now;
    } else {
        this->host_()->increment_rolling_code_counter(1);
    }
    return false;
}

template <typename Host>
DoorState Secplus2Door<Host>::door_state_reported(DoorState door_state)
{
    const bool stop_answered = this->press_.unanswered && this->press_.nibble == static_cast<uint8_t>(DoorAction::STOP);
    if (door_state != this->press_.door_state || door_state == DoorState::OPENING || door_state == DoorState::CLOSING) {
        // A status with the state from before the press can predate it: only a change answers it
        this->press_.unanswered = false;
    }
    const bool motor_ran = this->press_.motor_on;
    this->press_.motor_on = false; // from here on, a MOTOR_ON is news to the next status
    const auto* ratgdo = this->host_()->ratgdo_;
    if (stop_answered && !motor_ran && door_state == DoorState::STOPPED && *ratgdo->door_state == DoorState::CLOSED
        && *ratgdo->door_position == 0.0f) {
        // A STOP that beat the motor is answered STOPPED with no OPENING and no MOTOR_ON: still closed
        ESP_LOGI(TAG, "Door never left CLOSED");
        return DoorState::CLOSED;
    }
    return door_state;
}

template <typename Host>
void Secplus2Door<Host>::status_received(const Command& cmd)
{
    this->sync_reply_received(); // asked for or not, the opener is listening
    const DoorState door_state = to_DoorState(cmd.nibble, DoorState::UNKNOWN);
    this->host_()->ratgdo_->received(this->door_state_reported(door_state));
    this->host_()->ratgdo_->received(to_LightState((cmd.byte2 >> 1) & 1, LightState::UNKNOWN));
    this->host_()->ratgdo_->received(to_LockState((cmd.byte2 & 1), LockState::UNKNOWN));
    this->host_()->ratgdo_->received(to_ObstructionState((cmd.byte1 >> 6) & 1, ObstructionState::UNKNOWN));
    this->host_()->ratgdo_->received(to_LearnState((cmd.byte2 >> 5) & 1, LearnState::UNKNOWN));
}

} // namespace esphome::ratgdo::secplus2

#endif // RATGDO_SECPLUS2_DOOR_IMPL
