#pragma once

// Secplus2Door's definitions, included once by secplus2.cpp (the guard keeps them out of ESPHome's
// main.cpp), which supplies TAG and the Host

#ifdef RATGDO_SECPLUS2_DOOR_IMPL

#include "secplus2_door.h"

namespace esphome::ratgdo::secplus2 {

template <typename Host>
void Secplus2Door<Host>::door_action(DoorAction action)
{
    if (action == DoorAction::UNKNOWN) {
        return;
    }
    this->queue_command(door_press(action));
}

// A known light or lock state is sent as such, so a newer command replaces it in the queue; only an
// unknown one toggles
template <typename Host>
void Secplus2Door<Host>::state_command_(CommandType type, uint8_t action, uint8_t shown)
{
    static_assert(static_cast<uint8_t>(LightState::ON) == static_cast<uint8_t>(LightAction::ON)
            && static_cast<uint8_t>(LockState::LOCKED) == static_cast<uint8_t>(LockAction::LOCK)
            && static_cast<uint8_t>(LightState::UNKNOWN) == TOGGLE_NIBBLE && static_cast<uint8_t>(LockState::UNKNOWN) == TOGGLE_NIBBLE,
        "a known state is the action that names it; UNKNOWN is the toggle");
    if (action == TOGGLE_NIBBLE) {
        action = shown;
    }
    if (action > TOGGLE_NIBBLE) {
        return; // UNKNOWN
    }
    this->queue_command(Command(type, action));
}

template <typename Host>
void Secplus2Door<Host>::query_paired_devices(PairedDevice kind)
{
    ESP_LOGV(TAG, "Query paired devices of type: %s", LOG_STR_ARG(PairedDevice_to_string(kind)));
    this->queue_command(Command(CommandType::GET_PAIRED_DEVICES, static_cast<uint8_t>(kind)));
}

template <typename Host>
void Secplus2Door<Host>::query_paired_devices()
{
    for (uint8_t kind = static_cast<uint8_t>(PairedDevice::ALL); kind <= static_cast<uint8_t>(PairedDevice::ACCESSORY); kind++) {
        this->query_paired_devices(static_cast<PairedDevice>(kind));
    }
}

// Wipes paired devices from the opener's memory, then reads back the status and the counts
template <typename Host>
void Secplus2Door<Host>::clear_paired_devices(PairedDevice kind)
{
    if (kind == PairedDevice::UNKNOWN) {
        return;
    }
    if (!this->fits_(kind == PairedDevice::ALL ? CLEAR_ALL_PACKETS : CLEAR_ONE_PACKETS)) {
        return;
    }
    ESP_LOGW(TAG, "Clear paired devices of type: %s", LOG_STR_ARG(PairedDevice_to_string(kind)));
    // The opener has no clear for all of them: one clear per kind
    const bool all = kind == PairedDevice::ALL;
    for (uint8_t k = static_cast<uint8_t>(all ? PairedDevice::REMOTE : kind); k <= static_cast<uint8_t>(all ? PairedDevice::ACCESSORY : kind); k++) {
        this->queue_command(clear_paired_command(static_cast<PairedDevice>(k)));
    }
    this->query_status();
    if (all) {
        this->query_paired_devices();
    } else {
        this->query_paired_devices(kind);
    }
}

template <typename Host>
void Secplus2Door<Host>::learn_(uint8_t second_nibble)
{
    if (!this->fits_(LEARN_PACKETS)) {
        return;
    }
    this->queue_command(Command(CommandType::LEARN, LEARN_NIBBLE_IDLE));
    this->queue_command(Command(CommandType::LEARN, second_nibble));
    this->query_status();
}

// A sequence goes out whole or not at all: half a clear or a learn press leaves the opener half done
template <typename Host>
bool Secplus2Door<Host>::fits_(size_t packets)
{
    if (this->queue_.room() < packets) {
        ESP_LOGW(TAG, "Queue too full for %u commands", static_cast<unsigned>(packets));
        return false;
    }
    return true;
}

template <typename Host>
bool Secplus2Door<Host>::sync_pass()
{
    if (this->door_flags_.sync_probe_unanswered && !this->door_flags_.sync_settled
        && this->host_()->loop_time() - this->sync_probe_ms_ >= SYNC_ANSWER_WAIT_MS) {
        // After a crash the saved counter can be behind the opener's, which then ignores us: jump ahead
        // once. An answering opener needs none
        static_assert(MAX_CODES_WITHOUT_FLASH_WRITE == 60, "the log says +60");
        ESP_LOGW(TAG, "Sync unanswered, rolling code +60");
        this->host_()->increment_rolling_code_counter(MAX_CODES_WITHOUT_FLASH_WRITE);
        this->door_flags_.sync_settled = true;
    }

    const auto* ratgdo = this->parent_();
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
void Secplus2Door<Host>::apply_(DoorAction removed)
{
    if (removed != DoorAction::UNKNOWN) {
        this->parent_()->door_command_removed(removed);
    }
    if (!this->has_queued_packet()) {
        this->door_flags_.line_busy = false; // nothing left to wait for the line
    }
}

template <typename Host>
void Secplus2Door<Host>::queue_command(const Command& cmd)
{
    ESP_LOGV(TAG, "Send command: %s, data: %02X.%02X.%02X", LOG_STR_ARG(CommandType_to_string(cmd.type())), cmd.byte2, cmd.byte1,
        cmd.nibble());
    const bool was_idle = !this->has_queued_packet();
    this->apply_(this->queue_.add(cmd));
    if (was_idle) {
        // Only loop() sends: wake it rather than wait a loop interval
        this->host_()->wake_loop();
    }
}

template <typename Host>
DoorAction Secplus2Door<Host>::cancel_queued_door_commands()
{
    const DoorAction removed = this->queue_.cancel_door();
    this->apply_(removed);
    return removed;
}

template <typename Host>
void Secplus2Door<Host>::line_busy_(uint32_t now)
{
    if (!this->door_flags_.line_busy) {
        this->door_flags_.line_busy = true;
        this->door_flags_.collision_logged = false;
        this->line_busy_since_ms_ = now;
    } else if (now - this->line_busy_since_ms_ >= LINE_BUSY_WARN_MS) {
        // The opener is gone: nothing queued is wanted by the time it is back. Not latched: each wait
        // warns again
        static_assert(LINE_BUSY_WARN_MS == 10000, "the log says 10s");
        ESP_LOGW(TAG, "Line busy for 10s, GDO connected? Dropping queued commands");
        if (this->door_flags_.release_pending) {
            // The opener saw the press's code: the next command takes the one after it
            this->door_flags_.release_pending = false;
            this->host_()->increment_rolling_code_counter(1);
        }
        this->apply_(this->queue_.clear()); // nothing is left queued, so this frees the line
        if (this->ttc_flags_.toggle_queued) {
            // Its on-sent never comes: end the request (a dropped query is retried on its timer)
            ESP_LOGW(TAG, "TTC hold toggle dropped");
            this->end_ttc_request_();
        }
    }
}

template <typename Host>
bool Secplus2Door<Host>::transmit_queued(uint32_t now)
{
    if (now - this->last_tx_ms_ < TX_MIN_GAP_MS) {
        return true;
    }
    // The release keeps the press's code: a sync can move the counter in between
    Command cmd;
    uint32_t code;
    uint8_t intent = 0; // a press's DoorAction as queued, before DoorControl picked what goes out
    if (this->door_flags_.release_pending) {
        cmd = door_release(this->press_nibble_);
        code = this->press_code_;
    } else {
        cmd = this->queue_.next();
        code = this->host_()->rolling_code();
        if (cmd.type() == CommandType::DOOR_ACTION) {
            intent = cmd.nibble();
            const DoorAction due = this->parent_()->door_press_due(static_cast<DoorAction>(intent));
            if (due == DoorAction::UNKNOWN) {
                this->apply_(this->queue_.cancel_door());
                return true;
            }
            cmd.set_nibble(static_cast<uint8_t>(due));
        }
    }
    const bool query = CommandQueue::kind_of(cmd) == CommandQueue::Kind::QUERY; // a release is a DOOR_ACTION
    if (!this->host_()->transmit_packet(cmd, code)) {
        this->line_busy_(now);
        if (!this->door_flags_.collision_logged) {
            // Once per wait; a wait to read first is no collision
            this->door_flags_.collision_logged = true;
            ESP_LOGD(TAG, "Collision detected, waiting to send packet");
        }
        return false;
    }
    this->last_tx_ms_ = now;
    this->door_flags_.line_busy = false;
    if (query && !this->door_flags_.sync_probe_unanswered) {
        // A sync counts as unanswered only once a query went out and its answer is overdue
        this->door_flags_.sync_probe_unanswered = true;
        this->sync_probe_ms_ = now;
    }
    if (this->door_flags_.release_pending) {
        this->door_flags_.release_pending = false;
    } else {
        this->queue_.pop_next();
    }
    this->ttc_sent_(cmd);
    if (cmd.is_door_press()) {
        this->door_flags_.release_pending = true;
        this->press_nibble_ = cmd.nibble();
        this->press_code_ = code;
        this->parent_()->door_press_sent(static_cast<DoorAction>(intent), now);
    } else {
        this->host_()->increment_rolling_code_counter(1);
    }
    return false;
}

template <typename Host>
void Secplus2Door<Host>::status_received(const Command& cmd)
{
    this->sync_reply_received(); // asked for or not, the opener is listening
    const DoorState door_state = to_DoorState(cmd.nibble(), DoorState::UNKNOWN);
    this->parent_()->received(door_state);
    this->parent_()->received(to_LightState((cmd.byte2 >> 1) & 1, LightState::UNKNOWN));
    this->parent_()->received(to_LockState((cmd.byte2 & 1), LockState::UNKNOWN));
    this->parent_()->received(to_ObstructionState((cmd.byte1 >> 6) & 1, ObstructionState::UNKNOWN));
    this->parent_()->received(to_LearnState((cmd.byte2 >> 5) & 1, LearnState::UNKNOWN));
}

template <typename Host>
void Secplus2Door<Host>::count_received(const Command& cmd)
{
    this->sync_reply_received();
    if (cmd.type() == CommandType::OPENINGS) {
        this->parent_()->received(Openings { static_cast<uint16_t>((cmd.byte1 << 8) | cmd.byte2), cmd.nibble() });
    } else {
        this->parent_()->received(PairedDeviceCount { to_PairedDevice(cmd.nibble(), PairedDevice::UNKNOWN), cmd.byte2 });
    }
}

template <typename Host>
void Secplus2Door<Host>::set_ttc_hold(bool hold)
{
    if (this->ttc_flags_.outstanding) {
        // One request at a time: a second toggle before the first shows would undo it
        ESP_LOGW(TAG, "TTC hold not sent: the last request is not finished");
        this->parent_()->ttc_state.notify();
        return;
    }
    if (!ttc_enabled_or_warn_(*this->parent_()->ttc_state)) {
        // Publish the reported state again so the switch goes back to it
        this->parent_()->ttc_state.notify();
        return;
    }
    // The reported state can be stale (a HOLD or REL at the wall control is not broadcast at once),
    // and a toggle sent on it could do the opposite of the request, so ask first and decide on the
    // reply, even when the request seems to match already
    this->ttc_flags_ = TtcFlags { };
    this->ttc_flags_.hold_requested = hold;
    this->ttc_flags_.outstanding = true;
    this->query_ttc_hold_(TTC_QUERY_TRIES);
}

template <typename Host>
bool Secplus2Door<Host>::ttc_enabled_or_warn_(TtcState state)
{
    if (ttc_is_enabled(state)) {
        return true;
    }
    ESP_LOGW(TAG, "TTC hold not sent: TTC state is %s", LOG_STR_ARG(TtcState_to_string(state)));
    return false;
}

template <typename Host>
bool Secplus2Door<Host>::ttc_toggle_needed_()
{
    const TtcState state = *this->parent_()->ttc_state;
    return ttc_enabled_or_warn_(state) && !this->ttc_shows_request_(state);
}

template <typename Host>
void Secplus2Door<Host>::clear_ttc_request_()
{
    const bool hold = this->ttc_flags_.hold_requested;
    this->ttc_flags_ = TtcFlags { };
    this->ttc_flags_.hold_requested = hold;
    this->parent_()->cancel_timeout(scheduler_ids::TIMEOUT_TTC_HOLD);
}

template <typename Host>
void Secplus2Door<Host>::end_ttc_request_()
{
    this->clear_ttc_request_();
    // The switch goes back to the reported state
    this->parent_()->ttc_state.notify();
}

template <typename Host>
void Secplus2Door<Host>::query_ttc_hold_(uint8_t tries)
{
    // ttc_state_received() goes on from here once a TTC_STATE read after a query arrives
    if (tries == 0) {
        ESP_LOGW(TAG, "TTC hold not sent: no TTC state reply");
        this->end_ttc_request_();
        return;
    }
    this->queue_command(Command(CommandType::TTC_GET_STATE, 1));
    this->parent_()->set_timeout(scheduler_ids::TIMEOUT_TTC_HOLD, TTC_QUERY_RETRY_MS, [this, tries] { this->query_ttc_hold_(tries - 1); });
}

template <typename Host>
void Secplus2Door<Host>::queue_ttc_toggle_()
{
    // Decided on the fresh state just read. A full queue would drop the toggle without a word, and
    // the request would wait for it forever
    if (!this->ttc_toggle_needed_() || !this->fits_(1)) {
        this->end_ttc_request_();
        return;
    }
    // byte1 4 is what an 880LM wall control sends for both HOLD and REL, so it toggles (5 would
    // disable TTC); nibble 1, as the wall control sends it. ttc_sent_() goes on once it is out
    this->ttc_flags_.toggle_queued = true;
    this->queue_command(Command(CommandType::TTC_ACTION, 1, 0x04));
}

template <typename Host>
void Secplus2Door<Host>::ttc_sent_(const Command& cmd)
{
    if (!this->ttc_flags_.outstanding) {
        return;
    }
    if (cmd.type() == CommandType::TTC_GET_STATE && !this->ttc_flags_.toggle_queued && !this->ttc_flags_.toggle_sent) {
        // Only a TTC_STATE read after a query went out is fresh. loop() reads anything buffered
        // before it sends, so that is any read from now on
        this->ttc_flags_.awaiting_state = true;
    } else if (cmd.type() == CommandType::TTC_ACTION) {
        // The switch follows only what the opener reports, so ask for the new state soon
        this->ttc_flags_.toggle_queued = false;
        this->ttc_flags_.toggle_sent = true;
        this->ttc_flags_.state_seen = false;
        this->parent_()->set_timeout(scheduler_ids::TIMEOUT_TTC_HOLD, TTC_TOGGLE_QUERY_MS, [this] { this->confirm_ttc_hold_(TTC_QUERY_TRIES); });
    }
}

template <typename Host>
void Secplus2Door<Host>::confirm_ttc_hold_(uint8_t tries)
{
    // ttc_state_received() ends this once the state shows the request
    if (tries == 0) {
        if (!this->ttc_flags_.state_seen) {
            ESP_LOGW(TAG, "TTC state queries after a hold toggle went unanswered");
        } else {
            ESP_LOGW(TAG, "TTC hold %s not confirmed: the opener reports %s", ONOFF(this->ttc_flags_.hold_requested),
                LOG_STR_ARG(TtcState_to_string(*this->parent_()->ttc_state)));
        }
        this->end_ttc_request_();
        return;
    }
    this->queue_command(Command(CommandType::TTC_GET_STATE, 1));
    this->parent_()->set_timeout(scheduler_ids::TIMEOUT_TTC_HOLD, TTC_QUERY_RETRY_MS, [this, tries] { this->confirm_ttc_hold_(tries - 1); });
}

template <typename Host>
void Secplus2Door<Host>::query_ttc_state(uint8_t tries)
{
    // ttc_state_received() ends this
    if (tries == 0) {
        ESP_LOGD(TAG, "TTC state queries at sync went unanswered; the opener may not have TTC");
        return;
    }
    this->queue_command(Command(CommandType::TTC_GET_STATE, 1));
    this->parent_()->set_timeout(scheduler_ids::TIMEOUT_TTC_STATE_QUERY, TTC_QUERY_RETRY_MS, [this, tries] { this->query_ttc_state(tries - 1); });
}

template <typename Host>
void Secplus2Door<Host>::ttc_state_received(const Command& cmd)
{
    if (cmd.byte1 == 0x01) {
        return; // a wall control acknowledging a broadcast, not a state
    }
    const TtcState state = to_TtcState(cmd.byte1, TtcState::TTC_UNKNOWN);
    if (state == TtcState::TTC_UNKNOWN) {
        ESP_LOGD(TAG, "Unknown TTC state 0x%02x", cmd.byte1);
        return;
    }
    this->sync_reply_received();
    this->parent_()->cancel_timeout(scheduler_ids::TIMEOUT_TTC_STATE_QUERY);
    this->parent_()->received(state);
    if (this->ttc_flags_.awaiting_state) {
        // The fresh state a hold request waits for: toggle only if it still differs
        this->ttc_flags_.awaiting_state = false;
        this->parent_()->cancel_timeout(scheduler_ids::TIMEOUT_TTC_HOLD);
        this->queue_ttc_toggle_();
        return;
    }
    if (!this->ttc_flags_.toggle_sent) {
        return; // no request, or read before its query went out: it decides nothing
    }
    // An unchanged report can come before a toggle takes effect, so only the requested state ends
    // the request
    this->ttc_flags_.state_seen = true;
    if (this->ttc_shows_request_(state)) {
        this->clear_ttc_request_(); // received() has just published the state
    }
}

} // namespace esphome::ratgdo::secplus2

#endif // RATGDO_SECPLUS2_DOOR_IMPL
