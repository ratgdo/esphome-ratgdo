#pragma once

// Definitions for Secplus2Door (secplus2_door.h). secplus2.cpp defines RATGDO_SECPLUS2_DOOR_IMPL and
// includes this once; the guard keeps it out of the main.cpp ESPHome generates, which includes every
// header in the component. The including file supplies TAG and the ESP_LOG macros. Host supplies
// transmit_packet(const Command&, uint32_t code) (false on a busy line), wake_loop(), rolling_code(),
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
    // Only the press is queued; transmit_queued() sends its release next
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
    const bool all = kind == PairedDevice::ALL;
    if (!this->queue_.has_room(all ? CLEAR_ALL_COMMANDS : CLEAR_ONE_KIND_COMMANDS, LOG_STR("clear paired devices"))) {
        return;
    }
    ESP_LOGW(TAG, "Clear paired devices of type: %s", LOG_STR_ARG(PairedDevice_to_string(kind)));
    if (all) {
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
    if (!this->queue_.has_room(LEARN_COMMANDS, LOG_STR("learn"))) {
        return;
    }
    this->queue_command(Command(CommandType::LEARN, LEARN_NIBBLE_IDLE));
    this->queue_command(Command(CommandType::LEARN, LEARN_NIBBLE_ACTIVATE));
    this->query_status();
}

template <typename Host>
void Secplus2Door<Host>::inactivate_learn()
{
    if (!this->queue_.has_room(LEARN_COMMANDS, LOG_STR("leaving learn"))) {
        return;
    }
    this->queue_command(Command(CommandType::LEARN, LEARN_NIBBLE_IDLE));
    this->queue_command(Command(CommandType::LEARN, LEARN_NIBBLE_IDLE));
    this->query_status();
}

template <typename Host>
bool Secplus2Door<Host>::sync_pass()
{
    if (this->queue_flags_.sync_retry && !this->queue_flags_.sync_answered && !this->queue_flags_.sync_code_jumped) {
        // The opener left the last pass unanswered. The counter is saved to flash only now and
        // then, so after a crash it can be behind codes the opener already accepted, and the
        // opener then ignores us: jump ahead once. When the opener answers, the code is fine
        ESP_LOGW(TAG, "No answer to the sync, moving the rolling code on by %u", MAX_CODES_WITHOUT_FLASH_WRITE);
        this->host_()->increment_rolling_code_counter(MAX_CODES_WITHOUT_FLASH_WRITE);
        this->queue_flags_.sync_code_jumped = true;
    }
    this->queue_flags_.sync_retry = true;
    this->queue_flags_.sync_answered = false;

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
void Secplus2Door<Host>::apply_(CommandQueue::Change change, uint16_t now)
{
    if (change.door_replaced) {
        this->host_()->ratgdo_->door_command_replaced(); // the newer command set the direction
    }
    if (change.door_dropped) {
        this->host_()->ratgdo_->door_command_dropped();
    }
    if (change.read_status) {
        // The light or lock state was set as if the dropped command went out: read it back, once
        // a packet has freed a slot if the queue is full
        if (this->queue_.full()) {
            this->queue_flags_.status_refresh_pending = true;
        } else {
            this->refresh_status_(now);
        }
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
    const uint32_t now = millis();
    if (this->repeats_sent_press_(cmd, toggle_closes, now)) {
        // A second press of the same button before the door has reported the first: the door
        // state DoorControl went by is from before that press, so this one would move it twice.
        // It is still the newest door command, so what was queued after the first goes
        this->apply_(this->queue_.replace(cmd), short_ms(now));
        ESP_LOGD(TAG, "Door command already sent");
        return;
    }
    const bool was_idle = !this->has_queued_packet();
    this->apply_(this->queue_.add(cmd, short_ms(now), toggle_closes), short_ms(now));
    if (was_idle) {
        // Only loop() sends, one packet a pass: wake it so the first one does not wait for the
        // next loop interval
        this->host_()->wake_loop();
    }
}

template <typename Host>
DoorState Secplus2Door<Host>::door_press_in_flight() const
{
    // A press the opener never answers stops counting once a door command would be dropped
    if (!this->press_.unanswered || ms_since(this->press_.ms, millis()) >= MAX_ACTION_WAIT_MS) {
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
void Secplus2Door<Host>::refresh_status_(uint16_t queued_ms)
{
    this->queue_.add(CommandType::GET_STATUS, queued_ms);
}

template <typename Host>
bool Secplus2Door<Host>::cancel_queued_door_commands()
{
    const CommandQueue::Change change = this->queue_.cancel_doors();
    this->apply_(change, short_ms(millis()));
    return change.door_dropped;
}

template <typename Host>
void Secplus2Door<Host>::line_busy_(uint32_t now)
{
    if (!this->line_.busy_now) {
        this->line_.busy_now = true;
        this->line_.busy_since_ms = now;
        ESP_LOGD(TAG, "Collision detected, waiting to send packet");
    } else if (!this->line_.warned && now - this->line_.busy_since_ms >= MAX_ACTION_WAIT_MS) {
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
    // A command that waited too long never goes out, whether the line was busy or the queue long
    this->apply_(this->queue_.drop_stale(short_ms(now)), short_ms(now));
    if (*this->host_()->ratgdo_->door_state == DoorState::CLOSED) {
        // A TOGGLE sent for a Close would open a door that closed while it waited
        this->apply_(this->queue_.drop_toggle_closes(), short_ms(now));
    }
    if (!this->has_queued_packet()) {
        return true;
    }
    // The release of a press goes out first, with the press's code: a sync can move the counter
    // in between. Anything else takes the current code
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
    if (this->press_.release_pending) {
        this->press_.release_pending = false;
    } else {
        this->queue_.pop_front();
    }
    if (this->queue_flags_.status_refresh_pending && !this->queue_.full()) {
        this->queue_flags_.status_refresh_pending = false;
        this->refresh_status_(short_ms(now));
    }
    if (is_door_press(cmd)) {
        // Its release goes next, one gap later, with the same code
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
void Secplus2Door<Host>::status_received(const Command& cmd)
{
    this->queue_flags_.sync_answered = true; // asked for or not, the opener is listening
    const DoorState door_state = to_DoorState(cmd.nibble, DoorState::UNKNOWN);
    if (door_state != this->press_.door_state || door_state == DoorState::OPENING || door_state == DoorState::CLOSING) {
        // The door has answered the last press. A status with the state from before the press
        // can be one the opener sent before it got there
        this->press_.unanswered = false;
    }
    this->host_()->ratgdo_->received(door_state);
    this->host_()->ratgdo_->received(to_LightState((cmd.byte2 >> 1) & 1, LightState::UNKNOWN));
    this->host_()->ratgdo_->received(to_LockState((cmd.byte2 & 1), LockState::UNKNOWN));
    this->host_()->ratgdo_->received(to_ObstructionState((cmd.byte1 >> 6) & 1, ObstructionState::UNKNOWN));
    this->host_()->ratgdo_->received(to_LearnState((cmd.byte2 >> 5) & 1, LearnState::UNKNOWN));
}

} // namespace esphome::ratgdo::secplus2

#endif // RATGDO_SECPLUS2_DOOR_IMPL
