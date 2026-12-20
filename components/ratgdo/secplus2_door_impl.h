#pragma once

// Secplus2Door's definitions, included once by secplus2.cpp (the guard keeps them out of ESPHome's
// main.cpp), which supplies TAG and the Host

#ifdef RATGDO_SECPLUS2_DOOR_IMPL

#include "esphome/core/helpers.h"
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
    this->clear_line_busy_if_idle_();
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
        this->queue_flushed_();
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
        cmd = door_release(this->door_flags_.press_nibble);
        code = this->press_code_;
    } else {
        cmd = this->queue_.next();
        code = this->host_()->rolling_code();
        if (!this->send_due_(cmd, intent)) {
            return true;
        }
    }
    const bool probe = is_sync_probe_(cmd); // a release is a DOOR_ACTION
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
    if (probe && !this->door_flags_.sync_probe_unanswered) {
        // A sync counts as unanswered only once a sync query went out and its answer is overdue
        this->door_flags_.sync_probe_unanswered = true;
        this->sync_probe_ms_ = now;
    }
    if (this->door_flags_.release_pending) {
        this->door_flags_.release_pending = false;
    } else {
        this->queue_.pop_next();
    }
    this->packet_sent_(cmd);
    if (cmd.is_door_press()) {
        this->door_flags_.release_pending = true;
        this->door_flags_.press_nibble = cmd.nibble();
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
        this->parent_()->received(Openings { encode_uint16(cmd.byte1, cmd.byte2), cmd.nibble() });
    } else {
        this->parent_()->received(PairedDeviceCount { to_PairedDevice(cmd.nibble(), PairedDevice::UNKNOWN), cmd.byte2 });
    }
}

template <typename Host>
void Secplus2Door<Host>::set_ttc_hold(bool hold)
{
    // One request at a time: a second toggle before the first shows would undo it
    if (this->ttc_idle_or_warn_(LOG_STR("hold")) && ttc_enabled_or_warn_(*this->parent_()->ttc_state)) {
        // The reported state can be stale (a HOLD or REL at the wall control is not broadcast at
        // once), and a toggle sent on it could do the opposite of the request, so ask first and
        // decide on the reply, even when the request seems to match already
        this->door_flags_.ttc_hold_requested = hold;
        this->door_flags_.ttc_phase = TtcPhase::QUERYING;
        this->query_ttc_(CommandType::TTC_GET_STATE, TTC_QUERY_TRIES);
        return;
    }
    // Refused: publish the reported state again so the switch goes back to it
    this->parent_()->ttc_state.notify();
}

template <typename Host>
void Secplus2Door<Host>::set_ttc_limit(uint16_t seconds)
{
    if (seconds == TTC_SECONDS_UNKNOWN) {
        // The select's Other (ttc_limit_option_seconds() past the times)
        ESP_LOGI(TAG, "TTC limit not sent: Other only shows a limit set elsewhere");
    } else if (!ttc_limit_is_option(seconds)) {
        ESP_LOGW(TAG, "TTC limit not sent: %us is not an allowed value", seconds);
    } else if (this->ttc_limit_allowed_or_warn_()) {
        // Off is the disable action proven on the wire; a time is sent as the wall control sets it.
        // packet_sent_() goes on once it is out
        ESP_LOGD(TAG, "Set TTC limit: %us", seconds);
        this->ttc_limit_seconds_ = seconds;
        this->door_flags_.ttc_phase = TtcPhase::LIMIT_QUEUED;
        this->queue_command(seconds == 0 ? ttc_command(CommandType::TTC_ACTION, TTC_ACTION_DISABLE) : ttc_set_limit_command(seconds));
        return;
    }
    // Refused: publish the opener's limit again so the select goes back to it
    this->parent_()->ttc_limit.notify();
}

template <typename Host>
bool Secplus2Door<Host>::ttc_idle_or_warn_(const LogString* what) const
{
    if (this->door_flags_.ttc_phase == TtcPhase::IDLE) {
        return true;
    }
    ESP_LOGW(TAG, "TTC %s not sent: the last TTC request is not finished", LOG_STR_ARG(what));
    return false;
}

template <typename Host>
bool Secplus2Door<Host>::ttc_limit_allowed_or_warn_()
{
    return this->ttc_idle_or_warn_(LOG_STR("limit")) && this->ttc_limit_safe_or_warn_() && this->fits_(1);
}

template <typename Host>
bool Secplus2Door<Host>::send_due_(Command& cmd, uint8_t& intent)
{
    switch (cmd.type()) {
    case CommandType::DOOR_ACTION: {
        // DoorControl picks what goes out, or cancels it
        intent = cmd.nibble();
        const DoorAction due = this->parent_()->door_press_due(static_cast<DoorAction>(intent));
        if (due != DoorAction::UNKNOWN) {
            cmd.set_nibble(static_cast<uint8_t>(due));
            return true;
        }
        this->apply_(this->queue_.cancel_door());
        return false;
    }
    case CommandType::TTC_SET_LIMIT:
    case CommandType::TTC_ACTION:
        // A limit request's packet: still safe, since a door command can overtake it in the queue
        if (this->door_flags_.ttc_phase != TtcPhase::LIMIT_QUEUED || !is_ttc_limit_packet_(cmd) || this->ttc_limit_safe_or_warn_()) {
            return true;
        }
        // Only this request is dropped, never resent; the select goes back to the opener's value
        this->end_ttc_request_();
        break;
    case CommandType::TTC_STATE:
        // ratgdo's answer to the opener's auto close check: only while still counting (a wall
        // control's answer removes it from the queue)
        if (*this->parent_()->ttc_state == TtcState::TTC_ENABLED_COUNTING) {
            return true;
        }
        ESP_LOGD(TAG, "Auto close check answer dropped: no longer needed");
        break;
    default:
        return true;
    }
    this->queue_.pop_next();
    this->clear_line_busy_if_idle_();
    return false;
}

template <typename Host>
bool Secplus2Door<Host>::ttc_limit_safe_or_warn_()
{
    // A new limit takes effect on the next countdown: with the door closed and still there is none,
    // so a shorter limit cannot close an open door at once. transmit_queued() checks again just
    // before the limit goes out, since a door command can overtake it in the queue
    auto* ratgdo = this->parent_();
    const LogString* detail = nullptr;
    const LogString* why = ratgdo->door_not_idle_reason(&detail, this->door_command_in_flight_());
    const TtcState state = *ratgdo->ttc_state;
    if (why == nullptr) {
        if (state == TtcState::TTC_ENABLED_HOLDING) {
            why = LOG_STR("release the hold first"); // a limit sent while holding releases the hold
        } else if (state != TtcState::TTC_ENABLED_READY && !ttc_is_disabled(state)) {
            why = LOG_STR("TTC state is ");
            detail = TtcStateLabels::get_log_str(state, TtcState::TTC_UNKNOWN);
        } else {
            return true;
        }
    }
    ESP_LOGW(TAG, "TTC limit not sent: %s%s", LOG_STR_ARG(why), detail == nullptr ? "" : LOG_STR_ARG(detail));
    return false;
}

template <typename Host>
bool Secplus2Door<Host>::ttc_enabled_or_warn_(TtcState state)
{
    // The states a hold/release toggle acts on
    if (state == TtcState::TTC_ENABLED_READY || state == TtcState::TTC_ENABLED_COUNTING || state == TtcState::TTC_ENABLED_HOLDING) {
        return true;
    }
    ESP_LOGW(TAG, "TTC hold not sent: TTC state is %s", LOG_STR_ARG(TtcStateLabels::get_log_str(state, TtcState::TTC_UNKNOWN)));
    return false;
}

template <typename Host>
void Secplus2Door<Host>::clear_ttc_request_()
{
    this->door_flags_.ttc_phase = TtcPhase::IDLE;
    this->door_flags_.ttc_state_seen = false;
    this->door_flags_.ttc_read_back_limit = false;
    this->parent_()->cancel_timeout(scheduler_ids::TIMEOUT_TTC_QUERY);
}

template <typename Host>
void Secplus2Door<Host>::end_ttc_request_()
{
    const bool limit = this->ttc_limit_phase_();
    this->clear_ttc_request_();
    // The switch goes back to the reported state, the select to the reported limit
    if (limit) {
        this->parent_()->ttc_limit.notify();
    } else {
        this->parent_()->ttc_state.notify();
    }
}

template <typename Host>
void Secplus2Door<Host>::query_ttc_(CommandType type, uint8_t tries)
{
    if (tries > 0) {
        this->queue_command(ttc_command(type));
        this->parent_()->set_timeout(scheduler_ids::TIMEOUT_TTC_QUERY, TTC_QUERY_RETRY_MS, [this, type, tries] { this->query_ttc_(type, tries - 1); });
        return;
    }
    switch (this->door_flags_.ttc_phase) {
    case TtcPhase::IDLE:
        ESP_LOGD(TAG, "TTC state queries at sync went unanswered; the opener may not have TTC");
        return;
    case TtcPhase::TOGGLE_SENT:
        if (!this->door_flags_.ttc_state_seen) {
            ESP_LOGW(TAG, "TTC state queries after a hold toggle went unanswered");
        } else {
            ESP_LOGW(TAG, "TTC hold %s not confirmed: the opener reports %s", ONOFF(this->door_flags_.ttc_hold_requested),
                LOG_STR_ARG(TtcStateLabels::get_log_str(*this->parent_()->ttc_state, TtcState::TTC_UNKNOWN)));
        }
        break;
    case TtcPhase::QUERYING:
    case TtcPhase::AWAITING_STATE:
    case TtcPhase::TOGGLE_QUEUED:
        ESP_LOGW(TAG, "TTC hold not sent: no TTC state reply");
        break;
    case TtcPhase::LIMIT_QUEUED:
    case TtcPhase::LIMIT_SENT:
    case TtcPhase::LIMIT_READ_BACK_QUEUED:
    case TtcPhase::LIMIT_CONFIRMING:
        this->ttc_limit_not_confirmed_(LOG_STR("no reply"), nullptr);
        return;
    }
    this->end_ttc_request_();
}

template <typename Host>
void Secplus2Door<Host>::ttc_limit_confirmed_()
{
    ESP_LOGD(TAG, "TTC limit %us confirmed", this->ttc_limit_seconds_);
    this->clear_ttc_request_(); // received() has just published it
}

template <typename Host>
void Secplus2Door<Host>::queue_ttc_toggle_()
{
    // Decided on the fresh state just read. A full queue would drop the toggle without a word, and
    // the request would wait for it forever
    const TtcState state = *this->parent_()->ttc_state;
    if (!ttc_enabled_or_warn_(state) || this->ttc_shows_request_(state) || !this->fits_(1)) {
        this->end_ttc_request_();
        return;
    }
    // byte1 4 is what an 880LM wall control sends for both HOLD and REL, so it toggles (5 would
    // disable TTC); nibble 1, as the wall control sends it. packet_sent_() goes on once it is out
    this->door_flags_.ttc_phase = TtcPhase::TOGGLE_QUEUED;
    this->queue_command(ttc_command(CommandType::TTC_ACTION, TTC_ACTION_TOGGLE_HOLD));
}

template <typename Host>
void Secplus2Door<Host>::packet_sent_(const Command& cmd)
{
    if (cmd.type() == CommandType::TTC_GET_STATE) {
        this->ttc_query_sent_ms_ = this->last_tx_ms_; // the opener passes it on
        if (this->door_flags_.ttc_phase == TtcPhase::QUERYING) {
            // Only a TTC_STATE read after a query went out is fresh. loop() reads anything buffered
            // before it sends, so that is any read from now on
            this->door_flags_.ttc_phase = TtcPhase::AWAITING_STATE;
            return;
        }
    } else if (cmd.type() == CommandType::TTC_STATE) {
        // ratgdo's answer went out: another queued behind a busy line (a second check) is not needed
        this->queue_.remove(CommandType::TTC_STATE);
        return;
    }
    if (cmd.type() == CommandType::TTC_ACTION && this->door_flags_.ttc_phase == TtcPhase::TOGGLE_QUEUED) {
        // The switch follows only what the opener reports, so ask for the new state soon
        this->door_flags_.ttc_phase = TtcPhase::TOGGLE_SENT;
        this->parent_()->set_timeout(
            scheduler_ids::TIMEOUT_TTC_QUERY, TTC_READ_BACK_MS, [this] { this->query_ttc_(CommandType::TTC_GET_STATE, TTC_QUERY_TRIES); });
    } else if (is_ttc_limit_packet_(cmd) && this->door_flags_.ttc_phase == TtcPhase::LIMIT_QUEUED) {
        // Read it back soon: only a reply to a query sent after it decides
        this->door_flags_.ttc_phase = TtcPhase::LIMIT_SENT;
        this->ttc_read_back_(this->ttc_limit_seconds_ != 0, TTC_READ_BACK_MS);
    } else if (cmd.type() == this->ttc_read_back_type_() && this->door_flags_.ttc_phase == TtcPhase::LIMIT_READ_BACK_QUEUED) {
        // Only the read-back query moves the request on: one someone else queued (a wall control's
        // set seen on the line) can go out sooner, and its reply only shows the limit
        this->door_flags_.ttc_phase = TtcPhase::LIMIT_CONFIRMING;
    }
}

template <typename Host>
void Secplus2Door<Host>::ttc_read_back_(bool limit, uint32_t delay_ms)
{
    this->door_flags_.ttc_read_back_limit = limit;
    this->parent_()->set_timeout(scheduler_ids::TIMEOUT_TTC_QUERY, delay_ms, [this] {
        this->door_flags_.ttc_phase = TtcPhase::LIMIT_READ_BACK_QUEUED;
        this->query_ttc_(this->ttc_read_back_type_(), TTC_QUERY_TRIES);
    });
}

template <typename Host>
void Secplus2Door<Host>::ttc_limit_not_confirmed_(const LogString* why, const LogString* detail)
{
    ESP_LOGW(TAG, "TTC limit %us not confirmed: %s%s", this->ttc_limit_seconds_, LOG_STR_ARG(why), detail == nullptr ? "" : LOG_STR_ARG(detail));
    this->end_ttc_request_();
}

template <typename Host>
void Secplus2Door<Host>::ttc_request_dropped_(const LogString* what)
{
    ESP_LOGW(TAG, "TTC %s dropped", LOG_STR_ARG(what));
    this->end_ttc_request_();
}

template <typename Host>
void Secplus2Door<Host>::queue_flushed_()
{
    if (this->door_flags_.ttc_phase == TtcPhase::TOGGLE_QUEUED) {
        // The toggle never goes out: end the request (a dropped query is retried on its timer)
        this->ttc_request_dropped_(LOG_STR("hold toggle"));
    } else if (this->door_flags_.ttc_phase == TtcPhase::LIMIT_QUEUED) {
        this->ttc_request_dropped_(LOG_STR("limit"));
    }
}

template <typename Host>
void Secplus2Door<Host>::ttc_state_received(const Command& cmd)
{
    if (cmd.byte1 == TTC_WALL_CONTROL_ACK) {
        // A wall control answering the opener's check, not a state: ratgdo's answer is not needed,
        // whether it is still waiting to be queued or already queued behind a busy line
        this->queue_.remove(CommandType::TTC_STATE);
        this->clear_line_busy_if_idle_();
        if (this->parent_()->cancel_timeout(scheduler_ids::TIMEOUT_TTC_ANSWER)) {
            ESP_LOGI(TAG, "A wall control answered the opener's auto close check");
        }
        return;
    }
    const TtcState state = to_TtcState(cmd.byte1, TtcState::TTC_UNKNOWN);
    // A limit request reading the state back: Off, or a time sent while Disabled whose limit matched
    const bool state_confirming = this->ttc_confirming_with_(CommandType::TTC_GET_STATE);
    if (state == TtcState::TTC_UNKNOWN) {
        const TtcPhase phase = this->door_flags_.ttc_phase;
        if (state_confirming || phase == TtcPhase::AWAITING_STATE || phase == TtcPhase::TOGGLE_SENT) {
            // The opener answered the request with nothing it can act on: say so now rather than
            // later blame the opener for not answering
            ESP_LOGW(TAG, "TTC %s request ended: unknown TTC state 0x%02x", LOG_STR_ARG(state_confirming ? LOG_STR("limit") : LOG_STR("hold")),
                cmd.byte1);
            this->end_ttc_request_();
        } else {
            // No request, or one whose query or toggle still waits to go out: it decides nothing
            ESP_LOGD(TAG, "Unknown TTC state 0x%02x", cmd.byte1);
        }
        return;
    }
    this->sync_reply_received();
    // The opener's own report: Counting taken from a countdown needs no read-back
    this->parent_()->cancel_timeout(scheduler_ids::TIMEOUT_TTC_COUNTING_CHECK);
    const TtcState was = *this->parent_()->ttc_state;
    this->parent_()->received(state);
    // Read the limit again when TTC comes back on (it can be turned on without a TTC_SET_LIMIT on the
    // line), and once more when the sync's state query is answered but its one limit query was not
    // The sync's state queries are the only ones retried with no request in progress: their timer
    // still pending means this answers them, and they stop here
    const bool sync_answered
        = this->door_flags_.ttc_phase == TtcPhase::IDLE && this->parent_()->cancel_timeout(scheduler_ids::TIMEOUT_TTC_QUERY);
    if ((ttc_is_disabled(was) && !ttc_is_disabled(state))
        || (sync_answered && *this->parent_()->ttc_limit == TTC_SECONDS_UNKNOWN)) {
        this->query_ttc_limit_();
    }
    if (was == TtcState::TTC_ENABLED_COUNTING && state != TtcState::TTC_ENABLED_COUNTING) {
        // Counting ended: ratgdo's answer to its check, waiting or queued behind a busy line, is
        // not needed, and must not answer a later check before that check's own wait
        this->parent_()->cancel_timeout(scheduler_ids::TIMEOUT_TTC_ANSWER);
        this->queue_.remove(CommandType::TTC_STATE);
        this->clear_line_busy_if_idle_();
    }
    if (state != TtcState::TTC_ENABLED_COUNTING) {
        // Only a countdown in progress is shown
        this->parent_()->received(TtcCountdown { TTC_SECONDS_UNKNOWN });
    } else if (*this->parent_()->ttc_countdown == TTC_SECONDS_UNKNOWN) {
        // Counting, and the countdown is not known (one read before this state was dropped): ask
        // rather than wait up to a minute for the opener's next broadcast
        this->query_ttc_countdown_();
    }
    if (state_confirming) {
        // Off must show a disabled state; a time must show TTC on again
        if (ttc_is_disabled(state) == (this->ttc_limit_seconds_ == 0)) {
            this->ttc_limit_confirmed_();
        } else {
            this->ttc_limit_not_confirmed_(LOG_STR("the opener reports TTC "), TtcStateLabels::get_log_str(state, TtcState::TTC_UNKNOWN));
        }
        return;
    }
    switch (this->door_flags_.ttc_phase) {
    case TtcPhase::AWAITING_STATE:
        // The fresh state a hold request waits for: toggle only if it still differs
        this->parent_()->cancel_timeout(scheduler_ids::TIMEOUT_TTC_QUERY);
        this->queue_ttc_toggle_();
        return;
    case TtcPhase::TOGGLE_SENT:
        // An unchanged report can come before a toggle takes effect, so only the requested state
        // ends the request
        this->door_flags_.ttc_state_seen = true;
        if (this->ttc_shows_request_(state)) {
            this->clear_ttc_request_(); // received() has just published the state
        }
        return;
    default:
        return; // read before the query went out, or while the toggle or limit waits: it decides nothing
    }
}

template <typename Host>
void Secplus2Door<Host>::ttc_received(const Command& cmd)
{
    switch (cmd.type()) {
    case CommandType::TTC_STATE:
        this->ttc_state_received(cmd);
        return;
    case CommandType::TTC_LIMIT:
        this->ttc_limit_received(encode_uint16(cmd.byte1, cmd.byte2));
        return;
    case CommandType::TTC_COUNTDOWN:
        this->ttc_countdown_received(encode_uint16(cmd.byte1, cmd.byte2));
        return;
    case CommandType::TTC_SET_LIMIT:
        ESP_LOGD(TAG, "TTC limit set to %us by another device", encode_uint16(cmd.byte1, cmd.byte2));
        this->query_ttc_limit_();
        return;
    case CommandType::TTC_GET_STATE:
        this->ttc_check_received();
        return;
    default:
        return;
    }
}

template <typename Host>
void Secplus2Door<Host>::ttc_check_received()
{
    if (this->host_()->loop_time() - this->ttc_query_sent_ms_ < TTC_RELAYED_QUERY_MS) {
        ESP_LOGD(TAG, "Auto close check ignored: our own query passed on");
        return;
    }
    this->delay_counting_check_();
    // Later, so a wall control that is there answers first (its answer cancels this). The opener
    // checks as counting starts, before it reports Counting, so the state is checked when it is due
    this->parent_()->set_timeout(scheduler_ids::TIMEOUT_TTC_ANSWER, TTC_ANSWER_DELAY_MS, [this] {
        const TtcState state = *this->parent_()->ttc_state;
        if (state == TtcState::TTC_ENABLED_COUNTING) {
            ESP_LOGI(TAG, "Answering the opener's auto close check as a wall control");
            // Checked again just before it goes out (send_due_())
            this->queue_command(ttc_command(CommandType::TTC_STATE, TTC_WALL_CONTROL_ACK));
        } else if ((state == TtcState::TTC_ENABLED_READY || state == TtcState::TTC_ENABLED_HOLDING) && this->ttc_countdown_ms_ != 0
            && this->host_()->loop_time() - this->ttc_countdown_ms_ < TTC_COUNTDOWN_RECENT_MS) {
            // The opener was counting a moment ago: its Counting report may be lost, and unanswered
            // it turns auto close off at zero
            ESP_LOGW(TAG, "Auto close check not answered: the state is %s after a countdown",
                LOG_STR_ARG(TtcStateLabels::get_log_str(state, TtcState::TTC_UNKNOWN)));
        } else {
            // Most likely another device asking for the state
            ESP_LOGD(TAG, "Auto close check not answered: the state is %s", LOG_STR_ARG(TtcStateLabels::get_log_str(state, TtcState::TTC_UNKNOWN)));
        }
    });
}

template <typename Host>
void Secplus2Door<Host>::ttc_limit_received(uint16_t seconds)
{
    this->sync_reply_received();
    this->parent_()->received(TtcLimit { seconds });
    if (!this->ttc_confirming_with_(CommandType::TTC_GET_LIMIT)) {
        return;
    }
    // Exactly what was sent; the option the select shows for it is not enough. No resend: the
    // opener did not take it, and a second try would not tell why
    if (seconds != this->ttc_limit_seconds_) {
        ESP_LOGW(TAG, "TTC limit %us not confirmed: the opener reports %us", this->ttc_limit_seconds_, seconds);
        this->end_ttc_request_();
    } else if (ttc_is_disabled(*this->parent_()->ttc_state)) {
        // Sent while disabled, and no report since shows TTC on: the opener may store a limit and
        // stay disabled, so confirmed only once the state shows TTC on. Only a state read after
        // this query goes out decides (packet_sent_())
        ESP_LOGD(TAG, "TTC limit %us read back; reading the TTC state", seconds);
        this->door_flags_.ttc_phase = TtcPhase::LIMIT_SENT;
        this->ttc_read_back_(false, 0);
    } else {
        this->ttc_limit_confirmed_();
    }
}

template <typename Host>
void Secplus2Door<Host>::ttc_countdown_received(uint16_t seconds)
{
    this->sync_reply_received();
    this->ttc_countdown_ms_ = this->host_()->loop_time() | 1;
    const TtcState state = *this->parent_()->ttc_state;
    if (!ttc_countdown_shown(state, seconds)) {
        ESP_LOGD(TAG, "TTC countdown %us ignored: the state is %s", seconds, LOG_STR_ARG(TtcStateLabels::get_log_str(state, TtcState::TTC_UNKNOWN)));
        return;
    }
    if (state != TtcState::TTC_ENABLED_COUNTING) {
        // Counting starting, the state following on its own. The opener checks next, so a
        // TTC_GET_STATE after it is its own, even inside TTC_RELAYED_QUERY_MS of ratgdo's query
        // (after a hold release it checked about 400 ms after it): end that window, without
        // another member. Not on the broadcasts while counting, which can land between ratgdo's
        // query and the opener passing it on. No state query here either, which would go out just
        // before the opener's check and make that look like ratgdo's query passed on
        this->ttc_query_sent_ms_ = this->host_()->loop_time() - TTC_RELAYED_QUERY_MS;
        // Counting, without waiting for the opener's report: that report can be lost (on the bench,
        // in garbage on the line just after the check), and the answer to the check needs Counting
        this->parent_()->received(TtcState::TTC_ENABLED_COUNTING);
        // A guess until the opener reports a state: read it back once if it does not
        this->schedule_counting_check_();
    }
    this->parent_()->received(TtcCountdown { seconds });
}

template <typename Host>
void Secplus2Door<Host>::delay_counting_check_()
{
    if (this->parent_()->cancel_timeout(scheduler_ids::TIMEOUT_TTC_COUNTING_CHECK)) {
        this->schedule_counting_check_();
    }
}

template <typename Host>
void Secplus2Door<Host>::schedule_counting_check_()
{
    this->parent_()->set_timeout(scheduler_ids::TIMEOUT_TTC_COUNTING_CHECK, TTC_COUNTING_CHECK_MS, [this] {
        // A hold request reads the state itself
        if (this->door_flags_.ttc_phase == TtcPhase::IDLE) {
            ESP_LOGD(TAG, "Reading the TTC state: Counting was taken from a countdown");
            this->queue_command(ttc_command(CommandType::TTC_GET_STATE));
        }
    });
}

} // namespace esphome::ratgdo::secplus2

#endif // RATGDO_SECPLUS2_DOOR_IMPL
