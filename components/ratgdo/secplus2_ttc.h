#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "ratgdo_state.h"
#include "secplus2_command.h"
#include "ttc_limit_options.h"

#include <cstdint>

namespace esphome::ratgdo::secplus2 {

// TTC queries: retried this often, this many times in all; openers without TTC never answer. A sync's
// and a request's share one timer: sync asks only while the state is unknown, a request needs it known
static constexpr uint32_t TTC_QUERY_RETRY_MS = 5000;
static constexpr uint8_t TTC_QUERY_TRIES = 3;
// Read back this soon after a hold toggle or limit, rather than wait up to 25 s for the opener's report
static constexpr uint32_t TTC_READ_BACK_MS = 1500;
// The opener relays a TTC_GET_STATE it receives about 160 ms later: one this soon after ours is that
static constexpr uint32_t TTC_RELAYED_QUERY_MS = 500;
// The opener checks the TTC state as counting starts and again about 10 s before zero, and turns auto
// close off when no wall control answers. ratgdo answers (TTC_STATE 0x01) this long after the check,
// after a paired wall control would (an 880LMW answered in 148 ms)
static constexpr uint32_t TTC_ANSWER_DELAY_MS = 300;
// Counting taken from a countdown is read back once this long after it or the check: past the relay window
static constexpr uint32_t TTC_COUNTING_CHECK_MS = TTC_ANSWER_DELAY_MS + TTC_RELAYED_QUERY_MS;
// A little over the opener's 63.5 s countdown period: an unanswered check this soon after one warns
static constexpr uint32_t TTC_COUNTDOWN_RECENT_MS = 70000;

// Security+ 2.0 auto close (TTC): the hold and limit requests, the sync's TTC queries, and the answer
// to the opener's auto close check (CRTP, mixed into Secplus2 next to Secplus2Door; definitions in
// secplus2_ttc_impl.h). The Host, a friend, forwards Secplus2Door's packet_due_(), packet_sent_() and
// queue_flushed_() hooks to ttc_send_due_(), ttc_packet_sent_() and ttc_queue_flushed_()
template <typename Host>
class Secplus2Ttc {
public:
    // The hold switch: toggles hold, as the wall control's HOLD/REL key does, when the reported state
    // differs from the request and is one the opener acts on, in a fresh reply to a state query. One
    // request at a time: others are refused until it is confirmed or given up on.
    void set_ttc_hold(bool hold);
    // The select's option: one of its times (Off turns auto close off), or Other, which sends nothing
    // and puts the select back. Only with the door closed and still and TTC Ready or Disabled, one
    // request at a time; checked again at send, read back, never resent
    void set_ttc_limit_option(size_t index);
    // Secplus2::sync() calls this after its first sync_pass_(), so the queries a sync waits for go
    // first. Not every Security+ 2.0 opener has TTC, so the sync does not wait for its state: one
    // query while it is unknown, retried on its own timer; the limit and countdown are asked once
    void sync_ttc()
    {
        const auto* ratgdo = this->parent_();
        const TtcState state = *ratgdo->ttc_state;
        this->ttc_flags_.limit_query_queued = false;
        if (state == TtcState::TTC_UNKNOWN) {
            // Only the state: its reply asks for the rest, so an opener without TTC gets nothing more
            this->query_ttc_(CommandType::TTC_GET_STATE, TTC_QUERY_TRIES);
            return;
        }
        this->query_missing_(state, false, true);
    }

protected:
    // Every packet handle_command_() does not handle itself; the one list of TTC packet types
    void ttc_received_(const Command& cmd);
    void ttc_state_received_(const Command& cmd);
    void ttc_limit_received_(uint16_t seconds);
    void ttc_countdown_received_(uint16_t seconds);
    void schedule_counting_check_();
    void ttc_check_received_();
    // The limit and the countdown, only when an entity shows them; a limit request's read-back uses
    // query_ttc_(). One limit query at a time; owed until a TTC_LIMIT arrives, so a full queue or a
    // lost reply leaves it to the next state report
    void query_limit_once_()
    {
        if constexpr (RATGDO_TTC_LIMIT_OBSERVED) {
            this->ttc_flags_.limit_owed = true;
            if (this->host_()->fits_(1)) {
                this->ttc_flags_.limit_query_queued = true;
                this->host_()->queue_command_(ttc_command(CommandType::TTC_GET_LIMIT));
            }
        }
    }
    void query_countdown_once_()
    {
        if constexpr (RATGDO_TTC_COUNTDOWN_OBSERVED) {
            this->host_()->queue_command_(ttc_command(CommandType::TTC_GET_COUNTDOWN));
        }
    }
    // What the sync and a state report ask for: the limit while unknown, owed or limit_stale, and
    // while Counting the countdown while unknown (or countdown_stale). A limit query that went out
    // with no TTC_LIMIT before the next report was lost, so that report asks again; a limit query
    // brings no state report, so an opener that never answers one gets at most one per report
    void query_missing_(TtcState state, bool limit_stale, bool countdown_stale)
    {
        const auto* ratgdo = this->parent_();
        if (!this->ttc_flags_.limit_query_queued
            && (limit_stale || this->ttc_flags_.limit_owed || *ratgdo->ttc_limit == TTC_SECONDS_UNKNOWN)) {
            this->query_limit_once_();
        }
        if (state == TtcState::TTC_ENABLED_COUNTING && (countdown_stale || *ratgdo->ttc_countdown == TTC_SECONDS_UNKNOWN)) {
            this->query_countdown_once_();
        }
    }
    // Whether a queued TTC packet about to go out is still wanted; false: Secplus2Door drops it
    bool ttc_send_due_(const Command& cmd);
    void ttc_packet_sent_(const Command& cmd);
    void ttc_queue_flushed_();

    // Retried every TTC_QUERY_RETRY_MS until a reply ends it or the tries run out
    void query_ttc_(CommandType type, uint8_t tries);
    bool ttc_limit_phase_() const { return this->ttc_flags_.phase >= TtcPhase::LIMIT_QUEUED; }
    // The limit, or the disable action for Off
    static bool is_ttc_limit_packet(const Command& cmd)
    {
        return cmd.type() == CommandType::TTC_SET_LIMIT || (cmd.type() == CommandType::TTC_ACTION && cmd.byte1 == TTC_ACTION_DISABLE);
    }
    // A time reads the limit back, then (sent while disabled) the state; Off reads the state
    CommandType ttc_read_back_type_() const
    {
        return this->ttc_flags_.read_back_limit ? CommandType::TTC_GET_LIMIT : CommandType::TTC_GET_STATE;
    }
    void ttc_read_back_(bool limit, uint32_t delay_ms);
    bool ttc_confirming_with_(CommandType query) const
    {
        return this->ttc_flags_.phase == TtcPhase::LIMIT_CONFIRMING && this->ttc_read_back_type_() == query;
    }
    void ttc_limit_confirmed_();
    // Whether the state shows the requested hold
    bool ttc_shows_request_(TtcState state) const { return ttc_is_holding(state) == this->ttc_flags_.hold_requested; }
    // Ends the request; end_ttc_request_() also publishes the reported state (or limit) again
    void clear_ttc_request_();
    void end_ttc_request_();
    // "TTC <what> not sent: <why><detail>", what being hold or limit
    static void warn_not_sent(const LogString* what, const LogString* why, const char* detail = "");
    // One TTC request at a time, hold or limit
    bool ttc_idle_or_warn_(const LogString* what) const;
    // Logs and returns false unless TTC is enabled
    static bool ttc_enabled_or_warn(TtcState state);
    // Why a limit may not go out now (detail: the door or TTC state named), nullptr when it may.
    // Checked again just before it goes out: a door command can overtake it in the queue
    const LogString* ttc_limit_refusal_(const char** detail);
    void queue_ttc_toggle_();

    Host* host_() { return static_cast<Host*>(this); }
    const Host* host_() const { return static_cast<const Host*>(this); }
    auto* parent_() { return this->host_()->ratgdo_; }

    // A hold or limit request's progress; the limit phases last (ttc_limit_phase_())
    enum class TtcPhase : uint8_t {
        IDLE, // no request
        QUERYING, // its query is queued: a TTC_STATE now decides nothing
        AWAITING_STATE, // its query went out: the next TTC_STATE decides the toggle
        TOGGLE_QUEUED, // its toggle is queued, not yet sent
        TOGGLE_SENT, // its toggle went out: TTC_STATE reports confirm it
        LIMIT_QUEUED, // a limit (or Off) is queued, not yet sent
        LIMIT_SENT, // it went out; its read-back waits for TTC_READ_BACK_MS
        LIMIT_READ_BACK_QUEUED, // its read-back query is queued
        LIMIT_CONFIRMING, // its read-back query went out: the next TTC_LIMIT (TTC_STATE for Off) decides
    };
    static_assert(static_cast<uint8_t>(TtcPhase::LIMIT_CONFIRMING) < (1 << 4), "every TtcPhase fits TtcFlags::phase (4 bits)");

    struct TtcFlags {
        TtcPhase phase : 4;
        bool hold_requested : 1; // what the hold request asks for
        bool state_seen : 1; // a TTC_STATE arrived since its toggle went out
        bool read_back_limit : 1; // a limit request's read-back asks for the limit, not the state
        bool limit_query_queued : 1; // query_limit_once_()'s query waits to go out
        bool limit_owed : 1; // query_limit_once_() asked and no TTC_LIMIT has arrived since its query went out
    };
    static_assert(sizeof(TtcFlags) == 2, "TtcFlags packs into two bytes, beside ttc_limit_seconds_");

    // When ratgdo's last TTC_GET_STATE went out; 16 bits would wrap every 65.5 s
    uint32_t ttc_query_sent_ms_ { 0 };
    // When the last TTC_COUNTDOWN arrived, with bit 0 set; 0 before any
    uint32_t ttc_countdown_ms_ { 0 };
    uint16_t ttc_limit_seconds_ { 0 }; // what a limit request sends, 0 for Off
    TtcFlags ttc_flags_ { };
};

} // namespace esphome::ratgdo::secplus2

#endif // PROTOCOL_SECPLUSV2
