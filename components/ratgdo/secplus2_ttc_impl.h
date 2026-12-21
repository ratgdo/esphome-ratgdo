#pragma once

// Secplus2Ttc's definitions, included once by secplus2.cpp (the guard keeps them out of ESPHome's
// main.cpp), which supplies TAG and the Host

#ifdef RATGDO_SECPLUS2_TTC_IMPL

#include "esphome/core/helpers.h"
#include "secplus2_ttc.h"

namespace esphome::ratgdo::secplus2 {

template <typename Host>
bool Secplus2Ttc<Host>::ttc_send_due(const Command& cmd)
{
    switch (cmd.type()) {
    case CommandType::TTC_SET_LIMIT:
    case CommandType::TTC_ACTION:
        if (this->ttc_flags_.phase != TtcPhase::LIMIT_QUEUED || !is_ttc_limit_packet_(cmd) || this->ttc_limit_safe_or_warn_()) {
            return true;
        }
        this->end_ttc_request_();
        return false;
    case CommandType::TTC_STATE:
        // ratgdo's answer: only while still counting
        if (*this->parent_()->ttc_state == TtcState::TTC_ENABLED_COUNTING) {
            return true;
        }
        ESP_LOGD(TAG, "Auto close check answer dropped: no longer needed");
        return false;
    default:
        return true;
    }
}

template <typename Host>
void Secplus2Ttc<Host>::set_ttc_hold(bool hold)
{
    // One request at a time: a second toggle before the first shows would undo it
    if (this->ttc_idle_or_warn_(LOG_STR("hold")) && ttc_enabled_or_warn_(*this->parent_()->ttc_state)) {
        // The reported state can be stale (a HOLD or REL at the wall control is not broadcast at
        // once), and a toggle sent on it could do the opposite of the request, so ask first and
        // decide on the reply, even when the request seems to match already
        this->ttc_flags_.hold_requested = hold;
        this->ttc_flags_.phase = TtcPhase::QUERYING;
        this->query_ttc_(CommandType::TTC_GET_STATE, TTC_QUERY_TRIES);
        return;
    }
    // Refused: publish the reported state again so the switch goes back to it
    this->parent_()->ttc_state.notify();
}

template <typename Host>
void Secplus2Ttc<Host>::set_ttc_limit_option(size_t index)
{
    if (index < TTC_LIMIT_OPTION_COUNT) {
        this->set_ttc_limit(ttc_limit_option_seconds(index));
        return;
    }
    ESP_LOGI(TAG, "TTC limit not sent: Other only shows a limit set elsewhere");
    this->parent_()->ttc_limit.notify();
}

template <typename Host>
void Secplus2Ttc<Host>::set_ttc_limit(uint16_t seconds)
{
    if (ttc_limit_option_index(seconds) == TTC_LIMIT_OPTION_OTHER) {
        ESP_LOGW(TAG, "TTC limit not sent: %us is not an allowed value", seconds);
    } else if (this->ttc_idle_or_warn_(LOG_STR("limit")) && this->ttc_limit_safe_or_warn_() && this->host_()->fits_(1)) {
        // Off is the disable action proven on the wire; a time is sent as the wall control sets it
        ESP_LOGD(TAG, "Set TTC limit: %us", seconds);
        this->ttc_limit_seconds_ = seconds;
        this->ttc_flags_.phase = TtcPhase::LIMIT_QUEUED;
        this->host_()->queue_command(seconds == 0 ? ttc_command(CommandType::TTC_ACTION, TTC_ACTION_DISABLE) : ttc_set_limit_command(seconds));
        return;
    }
    // Refused: the select goes back to the opener's limit
    this->parent_()->ttc_limit.notify();
}

template <typename Host>
bool Secplus2Ttc<Host>::ttc_idle_or_warn_(const LogString* what) const
{
    if (this->ttc_flags_.phase == TtcPhase::IDLE) {
        return true;
    }
    ESP_LOGW(TAG, "TTC %s not sent: the last TTC request is not finished", LOG_STR_ARG(what));
    return false;
}

template <typename Host>
bool Secplus2Ttc<Host>::ttc_limit_safe_or_warn_()
{
    // A new limit takes effect on the next countdown: with the door closed and still there is none,
    // so a shorter limit cannot close an open door at once
    auto* ratgdo = this->parent_();
    const DoorState door = ratgdo->effective_door_state();
    const TtcState state = *ratgdo->ttc_state;
    if (door != DoorState::CLOSED) {
        ESP_LOGW(TAG, "TTC limit not sent: the door is %s", LOG_STR_ARG(DoorState_to_string(door)));
    } else if (ratgdo->door_command_pending() || this->host_()->door_command_in_flight_()) {
        // An unanswered press counts ahead of the report
        ESP_LOGW(TAG, "TTC limit not sent: a door command is waiting to go out");
    } else if (*ratgdo->motor_state == MotorState::ON) {
        // Only adds to the rest: not every opener sends MOTOR_ON
        ESP_LOGW(TAG, "TTC limit not sent: the motor is running");
    } else if (state == TtcState::TTC_ENABLED_HOLDING) {
        ESP_LOGW(TAG, "TTC limit not sent: release the hold first"); // a limit sent while holding releases the hold
    } else if (state != TtcState::TTC_ENABLED_READY && !ttc_is_disabled(state)) {
        ESP_LOGW(TAG, "TTC limit not sent: TTC state is %s", LOG_STR_ARG(ttc_state_log_str(state)));
    } else {
        return true;
    }
    return false;
}

template <typename Host>
bool Secplus2Ttc<Host>::ttc_enabled_or_warn_(TtcState state)
{
    // The states a hold/release toggle acts on
    if (state == TtcState::TTC_ENABLED_READY || state == TtcState::TTC_ENABLED_COUNTING || state == TtcState::TTC_ENABLED_HOLDING) {
        return true;
    }
    ESP_LOGW(TAG, "TTC hold not sent: TTC state is %s", LOG_STR_ARG(ttc_state_log_str(state)));
    return false;
}

template <typename Host>
void Secplus2Ttc<Host>::clear_ttc_request_()
{
    this->ttc_flags_.phase = TtcPhase::IDLE;
    this->ttc_flags_.state_seen = false;
    this->ttc_flags_.read_back_limit = false;
    this->parent_()->cancel_timeout(scheduler_ids::TIMEOUT_TTC_QUERY);
}

template <typename Host>
void Secplus2Ttc<Host>::end_ttc_request_()
{
    const bool limit = this->ttc_limit_phase_();
    this->clear_ttc_request_();
    if (limit) {
        this->parent_()->ttc_limit.notify();
    } else {
        this->parent_()->ttc_state.notify();
    }
}

template <typename Host>
void Secplus2Ttc<Host>::query_ttc_(CommandType type, uint8_t tries)
{
    if (tries > 0) {
        this->host_()->queue_command(ttc_command(type));
        this->parent_()->set_timeout(scheduler_ids::TIMEOUT_TTC_QUERY, TTC_QUERY_RETRY_MS, [this, type, tries] { this->query_ttc_(type, tries - 1); });
        return;
    }
    if (this->ttc_limit_phase_()) {
        this->ttc_limit_not_confirmed_(LOG_STR("no reply"), nullptr);
        return;
    }
    switch (this->ttc_flags_.phase) {
    case TtcPhase::IDLE:
        ESP_LOGD(TAG, "TTC state queries at sync went unanswered; the opener may not have TTC");
        return;
    case TtcPhase::TOGGLE_SENT:
        if (!this->ttc_flags_.state_seen) {
            ESP_LOGW(TAG, "TTC state queries after a hold toggle went unanswered");
        } else {
            ESP_LOGW(TAG, "TTC hold %s not confirmed: the opener reports %s", ONOFF(this->ttc_flags_.hold_requested),
                LOG_STR_ARG(ttc_state_log_str(*this->parent_()->ttc_state)));
        }
        break;
    case TtcPhase::QUERYING:
    case TtcPhase::AWAITING_STATE:
    case TtcPhase::TOGGLE_QUEUED:
        ESP_LOGW(TAG, "TTC hold not sent: no TTC state reply");
        break;
    default:
        break;
    }
    this->end_ttc_request_();
}

template <typename Host>
void Secplus2Ttc<Host>::ttc_limit_confirmed_()
{
    ESP_LOGD(TAG, "TTC limit %us confirmed", this->ttc_limit_seconds_);
    this->clear_ttc_request_(); // received() has just published it
}

template <typename Host>
void Secplus2Ttc<Host>::queue_ttc_toggle_()
{
    // Decided on the fresh state just read. A full queue would drop the toggle without a word, and
    // the request would wait for it forever
    const TtcState state = *this->parent_()->ttc_state;
    if (!ttc_enabled_or_warn_(state) || this->ttc_shows_request_(state) || !this->host_()->fits_(1)) {
        this->end_ttc_request_();
        return;
    }
    // byte1 4 is what an 880LM wall control sends for both HOLD and REL, so it toggles (5 would
    // disable TTC); nibble 1, as the wall control sends it. ttc_packet_sent() goes on once it is out
    this->ttc_flags_.phase = TtcPhase::TOGGLE_QUEUED;
    this->host_()->queue_command(ttc_command(CommandType::TTC_ACTION, TTC_ACTION_TOGGLE_HOLD));
}

template <typename Host>
void Secplus2Ttc<Host>::ttc_packet_sent(const Command& cmd)
{
    if (cmd.type() == CommandType::TTC_GET_LIMIT && this->ttc_flags_.limit_query == LimitQuery::QUEUED) {
        this->ttc_flags_.limit_query = LimitQuery::SENT;
    }
    if (cmd.type() == CommandType::TTC_GET_STATE) {
        this->ttc_query_sent_ms_ = this->host_()->last_tx_ms_; // the opener passes it on
        if (this->ttc_flags_.phase == TtcPhase::QUERYING) {
            // loop() reads before it sends, so any TTC_STATE from now on answers this query
            this->ttc_flags_.phase = TtcPhase::AWAITING_STATE;
            return;
        }
    }
    if (cmd.type() == CommandType::TTC_ACTION && this->ttc_flags_.phase == TtcPhase::TOGGLE_QUEUED) {
        // The switch follows only what the opener reports, so ask for the new state soon
        this->ttc_flags_.phase = TtcPhase::TOGGLE_SENT;
        this->parent_()->set_timeout(
            scheduler_ids::TIMEOUT_TTC_QUERY, TTC_READ_BACK_MS, [this] { this->query_ttc_(CommandType::TTC_GET_STATE, TTC_QUERY_TRIES); });
    } else if (is_ttc_limit_packet_(cmd) && this->ttc_flags_.phase == TtcPhase::LIMIT_QUEUED) {
        // Read it back soon: only a reply to a query sent after it decides
        this->ttc_flags_.phase = TtcPhase::LIMIT_SENT;
        this->ttc_read_back_(this->ttc_limit_seconds_ != 0, TTC_READ_BACK_MS);
    } else if (cmd.type() == this->ttc_read_back_type_() && this->ttc_flags_.phase == TtcPhase::LIMIT_READ_BACK_QUEUED) {
        // Only our read-back moves on: another queued query can go out sooner
        this->ttc_flags_.phase = TtcPhase::LIMIT_CONFIRMING;
    }
}

template <typename Host>
void Secplus2Ttc<Host>::ttc_read_back_(bool limit, uint32_t delay_ms)
{
    this->ttc_flags_.read_back_limit = limit;
    this->parent_()->set_timeout(scheduler_ids::TIMEOUT_TTC_QUERY, delay_ms, [this] {
        this->ttc_flags_.phase = TtcPhase::LIMIT_READ_BACK_QUEUED;
        this->query_ttc_(this->ttc_read_back_type_(), TTC_QUERY_TRIES);
    });
}

template <typename Host>
void Secplus2Ttc<Host>::ttc_limit_not_confirmed_(const LogString* why, const LogString* detail)
{
    ESP_LOGW(TAG, "TTC limit %us not confirmed: %s%s", this->ttc_limit_seconds_, LOG_STR_ARG(why), detail == nullptr ? "" : LOG_STR_ARG(detail));
    this->end_ttc_request_();
}

template <typename Host>
void Secplus2Ttc<Host>::ttc_request_dropped_(const LogString* what)
{
    ESP_LOGW(TAG, "TTC %s dropped", LOG_STR_ARG(what));
    this->end_ttc_request_();
}

template <typename Host>
void Secplus2Ttc<Host>::ttc_queue_flushed()
{
    this->ttc_flags_.limit_query = LimitQuery::NONE; // a queued limit query is gone
    if (this->ttc_flags_.phase == TtcPhase::TOGGLE_QUEUED) {
        // The toggle never goes out: end the request (a dropped query is retried on its timer)
        this->ttc_request_dropped_(LOG_STR("hold toggle"));
    } else if (this->ttc_flags_.phase == TtcPhase::LIMIT_QUEUED) {
        this->ttc_request_dropped_(LOG_STR("limit"));
    }
}

template <typename Host>
void Secplus2Ttc<Host>::ttc_state_received(const Command& cmd)
{
    if (cmd.byte1 == TTC_WALL_CONTROL_ACK) {
        // A wall control answered the opener's check: ratgdo's answer is not needed
        if (this->parent_()->cancel_timeout(scheduler_ids::TIMEOUT_TTC_ANSWER)) {
            ESP_LOGI(TAG, "A wall control answered the opener's auto close check");
        }
        return;
    }
    const TtcState state = to_TtcState(cmd.byte1, TtcState::TTC_UNKNOWN);
    const bool state_confirming = this->ttc_confirming_with_(CommandType::TTC_GET_STATE);
    if (state == TtcState::TTC_UNKNOWN) {
        const TtcPhase phase = this->ttc_flags_.phase;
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
    this->host_()->sync_reply_received();
    // The opener's report settles Counting taken from a countdown
    this->parent_()->cancel_timeout(scheduler_ids::TIMEOUT_TTC_COUNTING_CHECK);
    const TtcState was = *this->parent_()->ttc_state;
    this->parent_()->received(state);
    if (this->ttc_flags_.phase == TtcPhase::IDLE) {
        // With no request, TIMEOUT_TTC_QUERY retries the sync's state query: answered
        this->parent_()->cancel_timeout(scheduler_ids::TIMEOUT_TTC_QUERY);
    }
    if (this->ttc_flags_.limit_query == LimitQuery::SENT) {
        // Its TTC_LIMIT was lost: ask again below. A limit query brings no TTC_STATE, so an opener
        // that never answers one gets at most one per state report
        this->ttc_flags_.limit_query = LimitQuery::NONE;
    }
    // The limit while unknown, and again when TTC comes back on (it can be turned on without a
    // TTC_SET_LIMIT); one query at a time
    if (this->ttc_flags_.limit_query == LimitQuery::NONE
        && (*this->parent_()->ttc_limit == TTC_SECONDS_UNKNOWN || (ttc_is_disabled(was) && !ttc_is_disabled(state)))) {
        this->query_ttc_once_(CommandType::TTC_GET_LIMIT, RATGDO_TTC_LIMIT_OBSERVED);
    }
    if (state != TtcState::TTC_ENABLED_COUNTING) {
        this->host_()->drop_queued_(CommandType::TTC_STATE); // ratgdo's answer is no longer needed
        this->parent_()->received(TtcCountdown { TTC_SECONDS_UNKNOWN });
    } else if (*this->parent_()->ttc_countdown == TTC_SECONDS_UNKNOWN) {
        // Ask rather than wait up to a minute for the next broadcast
        this->query_ttc_once_(CommandType::TTC_GET_COUNTDOWN, RATGDO_TTC_COUNTDOWN_OBSERVED);
    }
    if (state_confirming) {
        // Off must show a disabled state; a time must show TTC on again
        if (ttc_is_disabled(state) == (this->ttc_limit_seconds_ == 0)) {
            this->ttc_limit_confirmed_();
        } else {
            this->ttc_limit_not_confirmed_(LOG_STR("the opener reports TTC "), ttc_state_log_str(state));
        }
        return;
    }
    switch (this->ttc_flags_.phase) {
    case TtcPhase::AWAITING_STATE:
        // The fresh state a hold request waits for: toggle only if it still differs
        this->parent_()->cancel_timeout(scheduler_ids::TIMEOUT_TTC_QUERY);
        this->queue_ttc_toggle_();
        return;
    case TtcPhase::TOGGLE_SENT:
        // An unchanged report can come before a toggle takes effect, so only the requested state
        // ends the request
        this->ttc_flags_.state_seen = true;
        if (this->ttc_shows_request_(state)) {
            this->clear_ttc_request_(); // received() has just published the state
        }
        return;
    default:
        return; // read before the query went out, or while the toggle or limit waits
    }
}

template <typename Host>
void Secplus2Ttc<Host>::ttc_received(const Command& cmd)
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
        this->query_ttc_once_(CommandType::TTC_GET_LIMIT, RATGDO_TTC_LIMIT_OBSERVED);
        return;
    case CommandType::TTC_GET_STATE:
        this->ttc_check_received();
        return;
    default:
        return;
    }
}

template <typename Host>
void Secplus2Ttc<Host>::ttc_check_received()
{
    if (this->host_()->loop_time() - this->ttc_query_sent_ms_ < TTC_RELAYED_QUERY_MS) {
        ESP_LOGD(TAG, "Auto close check ignored: our own query passed on");
        return;
    }
    if (this->parent_()->cancel_timeout(scheduler_ids::TIMEOUT_TTC_COUNTING_CHECK)) {
        this->schedule_counting_check_(); // from the check
    }
    // An answer still queued for an earlier check would answer this one inside its window
    this->host_()->drop_queued_(CommandType::TTC_STATE);
    // Later, so a paired wall control answers first; the opener reports Counting after its check
    this->parent_()->set_timeout(scheduler_ids::TIMEOUT_TTC_ANSWER, TTC_ANSWER_DELAY_MS, [this] {
        const TtcState state = *this->parent_()->ttc_state;
        if (state == TtcState::TTC_ENABLED_COUNTING) {
            ESP_LOGI(TAG, "Answering the opener's auto close check as a wall control");
            this->host_()->queue_command(ttc_command(CommandType::TTC_STATE, TTC_WALL_CONTROL_ACK));
        } else if ((state == TtcState::TTC_ENABLED_READY || state == TtcState::TTC_ENABLED_HOLDING) && this->ttc_countdown_ms_ != 0
            && this->host_()->loop_time() - this->ttc_countdown_ms_ < TTC_COUNTDOWN_RECENT_MS) {
            // Counting a moment ago: its report may be lost, and the opener turns auto close off at zero
            ESP_LOGW(TAG, "Auto close check not answered: the state is %s after a countdown",
                LOG_STR_ARG(ttc_state_log_str(state)));
        } else {
            // Most likely another device asking for the state
            ESP_LOGD(TAG, "Auto close check not answered: the state is %s", LOG_STR_ARG(ttc_state_log_str(state)));
        }
    });
}

template <typename Host>
void Secplus2Ttc<Host>::ttc_limit_received(uint16_t seconds)
{
    this->ttc_flags_.limit_query = LimitQuery::NONE;
    this->host_()->sync_reply_received();
    this->parent_()->received(TtcLimit { seconds });
    if (!this->ttc_confirming_with_(CommandType::TTC_GET_LIMIT)) {
        return;
    }
    // Exactly what was sent; no resend, a second try would not tell why it failed
    if (seconds != this->ttc_limit_seconds_) {
        ESP_LOGW(TAG, "TTC limit %us not confirmed: the opener reports %us", this->ttc_limit_seconds_, seconds);
        this->end_ttc_request_();
    } else if (ttc_is_disabled(*this->parent_()->ttc_state)) {
        // Sent while disabled: the opener may store a limit and stay disabled, so the state decides
        ESP_LOGD(TAG, "TTC limit %us read back; reading the TTC state", seconds);
        this->ttc_flags_.phase = TtcPhase::LIMIT_SENT;
        this->ttc_read_back_(false, 0);
    } else {
        this->ttc_limit_confirmed_();
    }
}

template <typename Host>
void Secplus2Ttc<Host>::ttc_countdown_received(uint16_t seconds)
{
    this->host_()->sync_reply_received();
    this->ttc_countdown_ms_ = this->host_()->loop_time() | 1;
    const TtcState state = *this->parent_()->ttc_state;
    if (!ttc_countdown_shown(state, seconds)) {
        ESP_LOGD(TAG, "TTC countdown %us ignored: the state is %s", seconds, LOG_STR_ARG(ttc_state_log_str(state)));
        return;
    }
    if (state != TtcState::TTC_ENABLED_COUNTING) {
        // Counting starts and the opener checks next, even inside the relay window of our query (400 ms
        // after a hold release): end the window. No state query here; it would look like the relay
        this->ttc_query_sent_ms_ = this->host_()->loop_time() - TTC_RELAYED_QUERY_MS;
        // The opener's Counting report can be lost in line noise, and the answer needs Counting
        this->parent_()->received(TtcState::TTC_ENABLED_COUNTING);
        this->schedule_counting_check_();
    }
    this->parent_()->received(TtcCountdown { seconds });
}

template <typename Host>
void Secplus2Ttc<Host>::schedule_counting_check_()
{
    this->parent_()->set_timeout(scheduler_ids::TIMEOUT_TTC_COUNTING_CHECK, TTC_COUNTING_CHECK_MS, [this] {
        // A hold request reads the state itself
        if (this->ttc_flags_.phase == TtcPhase::IDLE) {
            ESP_LOGD(TAG, "Reading the TTC state: Counting was taken from a countdown");
            this->host_()->queue_command(ttc_command(CommandType::TTC_GET_STATE));
        }
    });
}

} // namespace esphome::ratgdo::secplus2

#endif // RATGDO_SECPLUS2_TTC_IMPL
