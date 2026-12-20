#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "ratgdo_state.h"
#include "secplus2_command_queue.h"

#include <cstdint>

namespace esphome::ratgdo::secplus2 {

// TTC state queries: an unanswered one goes again this often, this many times in all. Openers
// without TTC never answer, so nothing waits on them. A sync's queries and a hold or limit request's
// share one timer: sync asks only while the state is unknown, and a request needs a known state.
static constexpr uint32_t TTC_QUERY_RETRY_MS = 5000;
static constexpr uint8_t TTC_QUERY_TRIES = 3;
// After a hold toggle or a limit went out the state (or the limit) is asked for this soon (and
// retried as above), so the entity does not wait up to 25s for the opener's own report
static constexpr uint32_t TTC_READ_BACK_MS = 1500;
// The opener passes on a TTC_GET_STATE it receives (with its own id) about 160 ms after it: one
// this soon after ratgdo's own query is that, not the opener's own check
static constexpr uint32_t TTC_RELAYED_QUERY_MS = 500;
// When counting starts the opener asks for the TTC state on its own (about 100 ms before it reports
// Counting), asks again about 10 s before the countdown ends if nothing answered, and turns auto
// close off instead of closing when still no TTC wall control answers. ratgdo answers as one does
// (TTC_STATE byte1 0x01), this long after the check, while Counting, and only if no wall control
// answered meanwhile (a paired 880LMW answered after 148 ms), so a wall control that is there
// answers, and one that is gone (unpaired after a flash, or never installed) does not stop auto close
static constexpr uint32_t TTC_ANSWER_DELAY_MS = 300;
// Counting taken from a countdown (the opener's report of it can be lost) is read back once, this
// long after the countdown or the opener's check that follows it: after ratgdo's answer, and far
// enough past the check that neither can be taken for the other (TTC_RELAYED_QUERY_MS)
static constexpr uint32_t TTC_COUNTING_CHECK_MS = TTC_ANSWER_DELAY_MS + TTC_RELAYED_QUERY_MS;
// A countdown this recent (a little over the opener's 63.5 s broadcast period) means the opener
// was counting: a check then left unanswered warns, since the opener turns auto close off at zero
static constexpr uint32_t TTC_COUNTDOWN_RECENT_MS = 70000;

// Secplus2's commands, sending, sync and status decoding, split out for the host tests (CRTP; Secplus2
// on the device; definitions in secplus2_door_impl.h). Commands go out of a CommandQueue one packet
// per loop() pass, TX_MIN_GAP_MS apart; a press's release is always next, with the press's code.
template <typename Host>
class Secplus2Door {
public:
    // A Close is queued as CLOSE: DoorControl picks its TOGGLE fallback as it goes out
    void door_action(DoorAction action);
    void light_action(LightAction action)
    {
        this->state_command_(CommandType::LIGHT, static_cast<uint8_t>(action), static_cast<uint8_t>(*this->parent_()->light_state));
    }
    void lock_action(LockAction action)
    {
        this->state_command_(CommandType::LOCK, static_cast<uint8_t>(action), static_cast<uint8_t>(*this->parent_()->lock_state));
    }
    // Drops the door command not yet sent: which it was, or UNKNOWN
    DoorAction cancel_queued_door_commands();
    // The hold switch: toggles hold, as the wall control's HOLD/REL key does, when the reported state
    // differs from the request and is one the opener acts on, in a fresh reply to a state query. One
    // request at a time: others are refused until it is confirmed or given up on.
    void set_ttc_hold(bool hold);
    // The "Auto close time" select: sets the auto close limit, or turns auto close off for 0. Only
    // the select's times (ttc_limit_is_option()), only with the door closed and still and TTC
    // Ready or Disabled (a limit releases a hold), and one request at a time, the hold switch's
    // included; the door and TTC are checked again just before it goes out. The limit is then
    // read back: a reply that differs, or none, puts the select back. Never resent.
    void set_ttc_limit(uint16_t seconds);

    // Between any two packets, as the ratgdo firmware spaces its sends; the opener misses closer ones
    static constexpr uint32_t TX_MIN_GAP_MS = 150;
    // A line busy this long means the opener is gone: warn, as main does, and drop what is queued
    static constexpr uint16_t LINE_BUSY_WARN_MS = 10000;
    // A sync query unanswered this long counts as unanswered: the opener answers in about 1.1 s
    static constexpr uint16_t SYNC_ANSWER_WAIT_MS = 1500;
    // Codes that can go out between two flash saves of the counter (flash_write_interval 1min)
    static constexpr uint8_t MAX_CODES_WITHOUT_FLASH_WRITE = 60;

    // Secplus2::sync() calls this before its first sync_pass()
    void sync_started() { this->door_flags_.sync_probe_unanswered = this->door_flags_.sync_settled = false; }
    // Secplus2::sync() calls this after its first sync_pass(), so the queries a sync waits for go
    // first. Not every Security+ 2.0 opener has TTC, so the sync does not wait for its state: one
    // query while it is unknown, retried on its own timer. The limit (while unknown) and the
    // countdown (while the state is unknown or counting) are asked for once each
    void sync_ttc()
    {
        const auto* ratgdo = this->parent_();
        const TtcState state = *ratgdo->ttc_state;
        if (state == TtcState::TTC_UNKNOWN) {
            this->query_ttc_(CommandType::TTC_GET_STATE, TTC_QUERY_TRIES);
        }
        if (*ratgdo->ttc_limit == TTC_SECONDS_UNKNOWN) {
            this->query_ttc_limit_();
        }
        if (state == TtcState::TTC_UNKNOWN || state == TtcState::TTC_ENABLED_COUNTING) {
            this->query_ttc_countdown_();
        }
    }
    // A reply to a sync query: the opener accepts the code, so no jump for the rest of the sync
    void sync_reply_received()
    {
        this->door_flags_.sync_settled |= this->door_flags_.sync_probe_unanswered;
        this->door_flags_.sync_probe_unanswered = false;
    }

protected:
    // The door, light, lock, obstruction and learn states in a STATUS packet
    void status_received(const Command& cmd);
    // An OPENINGS or PAIRED_DEVICES reply, which a sync waits for
    void count_received(const Command& cmd);
    // A TTC packet: TTC_STATE, TTC_LIMIT, TTC_COUNTDOWN, the opener's TTC_GET_STATE check, or a
    // TTC_SET_LIMIT another device (a wall control) sent, which reads the new limit back. The one
    // list of them: Secplus2::handle_command() passes on everything it does not handle itself, and
    // anything else is ignored here
    void ttc_received(const Command& cmd);
    void ttc_state_received(const Command& cmd);
    void ttc_limit_received(uint16_t seconds);
    void ttc_countdown_received(uint16_t seconds);
    // Moves the read-back of Counting taken from a countdown (TTC_COUNTING_CHECK_MS) to start now,
    // if it is still due
    void delay_counting_check_();
    void schedule_counting_check_();
    // A TTC_GET_STATE from the opener: its auto close check (TTC_ANSWER_DELAY_MS)
    void ttc_check_received();
    // Reads the limit or the countdown for the entities that show them; nothing asks when none does.
    // A limit request's read-back goes through query_ttc_() instead, always
    void query_ttc_limit_()
    {
        if constexpr (RATGDO_TTC_LIMIT_OBSERVED) {
            this->queue_command(ttc_command(CommandType::TTC_GET_LIMIT));
        }
    }
    void query_ttc_countdown_()
    {
        if constexpr (RATGDO_TTC_COUNTDOWN_OBSERVED) {
            this->queue_command(ttc_command(CommandType::TTC_GET_COUNTDOWN));
        }
    }

    // The only way a command goes out
    void queue_command(const Command& cmd);
    void state_command_(CommandType type, uint8_t action, uint8_t shown);
    void query_status() { this->queue_command(CommandType::GET_STATUS); }
    void query_openings() { this->queue_command(CommandType::GET_OPENINGS); }
    void query_paired_devices(PairedDevice kind);
    // All kinds, ALL to ACCESSORY
    void query_paired_devices();
    void clear_paired_devices(PairedDevice kind);
    void activate_learn() { this->learn_(LEARN_NIBBLE_ACTIVATE); }
    void inactivate_learn() { this->learn_(LEARN_NIBBLE_IDLE); }
    // Sent as the wall control's learn button sends them; the status shows whether learn is on
    void learn_(uint8_t second_nibble);

    // Queues a query for every value still unknown; false once all are known
    bool sync_pass();
    // True if the count is known; otherwise queries it
    bool sync_paired_(uint8_t count, PairedDevice kind);

    // A sync query: its answer shows the opener takes our code, so one left unanswered moves the
    // code on (sync_pass). Not every query: one an opener may not support would jump it falsely
    static bool is_sync_probe_(const Command& cmd)
    {
        switch (cmd.type()) {
        case CommandType::GET_STATUS:
        case CommandType::GET_OPENINGS:
        case CommandType::GET_PAIRED_DEVICES:
            return true;
        default:
            return false;
        }
    }
    // Sends the next packet once the gap has passed; false when it sent one or found the line busy
    bool transmit_queued(uint32_t now);
    // loop()'s send: a buffered packet is read first (a press's release goes ahead of it), and the
    // wait counts toward the stuck-line flush. True if the pass may read
    bool send_pass_(uint32_t now, bool rx)
    {
        if (!this->has_queued_packet()) {
            return true;
        }
        if (rx && !this->door_flags_.release_pending) {
            this->line_busy_(now);
            return true;
        }
        return this->transmit_queued(now);
    }

    bool has_queued_packet() const { return !this->queue_.empty() || this->door_flags_.release_pending; }
    // A door command is queued, or a press went out and its release is next
    bool door_command_in_flight_() const { return this->queue_.has_door() || this->door_flags_.release_pending; }
    // DoorControl's hook for a door command the queue removed (what CommandQueue returns)
    void apply_(DoorAction removed);
    // Once nothing is queued, nothing waits for the line
    void clear_line_busy_if_idle_()
    {
        if (!this->has_queued_packet()) {
            this->door_flags_.line_busy = false;
        }
    }
    bool fits_(size_t packets);
    static constexpr size_t LEARN_PACKETS = 3; // two LEARN and the status
    static constexpr size_t CLEAR_ALL_PACKETS = 10; // four clears, the status and five counts
    static constexpr size_t CLEAR_ONE_PACKETS = 3; // one clear, the status and its count

    Host* host_() { return static_cast<Host*>(this); }
    // The RATGDOComponent the protocol reports to (RATGDOComponent itself in the tests' harness)
    auto* parent_() { return this->host_()->ratgdo_; }

    void line_busy_(uint32_t now);

    // transmit_queued()'s hook for a packet that went out, and line_busy_()'s once it dropped the queue
    void packet_sent_(const Command& cmd);
    void queue_flushed_();

    // Sends this TTC query (TTC_GET_STATE or TTC_GET_LIMIT), again every TTC_QUERY_RETRY_MS until a
    // reply ends it or the tries run out: a sync's while the state is unknown, a hold request's
    // before and after its toggle, or a limit request's read-back
    void query_ttc_(CommandType type, uint8_t tries);
    bool ttc_limit_phase_() const { return this->door_flags_.ttc_phase >= TtcPhase::LIMIT_QUEUED; }
    // A limit request's packet: the limit, or the disable action for Off
    static bool is_ttc_limit_packet_(const Command& cmd)
    {
        return cmd.type() == CommandType::TTC_SET_LIMIT || (cmd.type() == CommandType::TTC_ACTION && cmd.byte1 == TTC_ACTION_DISABLE);
    }
    // What a limit request's read-back asks for (ttc_read_back_limit): a time reads the limit back,
    // then (sent while disabled) the state; Off reads the state
    CommandType ttc_read_back_type_() const
    {
        return this->door_flags_.ttc_read_back_limit ? CommandType::TTC_GET_LIMIT : CommandType::TTC_GET_STATE;
    }
    // Schedules a limit request's read-back query of this type
    void ttc_read_back_(bool limit, uint32_t delay_ms);
    // A limit request whose read-back query (of this type) went out: the next reply to it decides
    bool ttc_confirming_with_(CommandType query) const
    {
        return this->door_flags_.ttc_phase == TtcPhase::LIMIT_CONFIRMING && this->ttc_read_back_type_() == query;
    }
    // Ends a limit request whose read-back shows it took. One that did not logs why and ends with
    // end_ttc_request_(), which puts the select back on the opener's value; never resent
    void ttc_limit_confirmed_();
    // Whether the state shows the requested hold
    bool ttc_shows_request_(TtcState state) const { return ttc_is_holding(state) == this->door_flags_.ttc_hold_requested; }
    // Ends the request; end_ttc_request_() also publishes the reported state (or limit) again
    void clear_ttc_request_();
    void end_ttc_request_();
    // One TTC request at a time, hold or limit: logs and returns false while one is in flight
    bool ttc_idle_or_warn_(const LogString* what) const;
    // Logs and returns false unless TTC is enabled
    static bool ttc_enabled_or_warn_(TtcState state);
    // Logs and returns false unless a limit may be sent now
    bool ttc_limit_allowed_or_warn_();
    // Logs and returns false unless the door and TTC are safe for a limit: checked when it is asked
    // for and again just before it goes out, since a door command can overtake it in the queue
    bool ttc_limit_safe_or_warn_();
    // Warn that the limit request is not confirmed (why, then detail when not nullptr) and end it
    void ttc_limit_not_confirmed_(const LogString* why, const LogString* detail);
    // Warn that a queued hold toggle or limit was dropped and end the request
    void ttc_request_dropped_(const LogString* what);
    // transmit_queued()'s check of the queued packet about to go out, whose state may have moved
    // on since it was queued: false if it was dropped. A door press gets the DoorAction DoorControl
    // picks (its queued one in intent); a limit request's packet must still be safe; ratgdo's
    // answer to the opener's auto close check must still be wanted
    bool send_due_(Command& cmd, uint8_t& intent);
    void queue_ttc_toggle_();

    // A hold or limit request's progress. The limit phases are last (ttc_limit_phase_())
    enum class TtcPhase : uint8_t {
        IDLE, // no request
        QUERYING, // its query is queued: a TTC_STATE now decides nothing
        AWAITING_STATE, // its query went out: the next TTC_STATE decides the toggle
        TOGGLE_QUEUED, // its toggle is queued, not yet sent
        TOGGLE_SENT, // its toggle went out: TTC_STATE reports confirm it
        LIMIT_QUEUED, // a limit (or Off) is queued, not yet sent
        LIMIT_SENT, // it went out; its read-back waits for TTC_READ_BACK_MS
        LIMIT_READ_BACK_QUEUED, // its read-back query is queued: only that query going out moves on
        LIMIT_CONFIRMING, // its read-back query went out: the next TTC_LIMIT (TTC_STATE for Off) decides
    };
    static_assert(static_cast<uint8_t>(TtcPhase::LIMIT_CONFIRMING) < (1 << 4), "every TtcPhase fits DoorFlags::ttc_phase (4 bits)");

    // Two bytes of flags: the two 4-bit fields share the first
    struct DoorFlags {
        TtcPhase ttc_phase : 4;
        uint8_t press_nibble : 4; // the last press's DoorAction, for its release
        bool release_pending : 1; // a press went out (press_code_, press_nibble): its release is next
        bool line_busy : 1; // the line is busy since line_busy_since_ms_, for the 10 s flush
        bool sync_probe_unanswered : 1; // a sync query went out at sync_probe_ms_ and no reply came since
        bool sync_settled : 1; // this sync got a reply or moved the rolling code on: no jump now
        bool collision_logged : 1; // this wait for the line logged its first collision
        bool ttc_hold_requested : 1; // what the hold request asks for
        bool ttc_state_seen : 1; // a TTC_STATE arrived since its toggle went out
        bool ttc_read_back_limit : 1; // a limit request's read-back asks for the limit, not the state
    };
    static_assert(sizeof(DoorFlags) == 2, "DoorFlags packs into two bytes");

    // Largest first, so no padding is left between them
    uint32_t last_tx_ms_ { 0 };
    uint32_t sync_probe_ms_ { 0 };
    uint32_t line_busy_since_ms_ { 0 };
    uint32_t press_code_ { 0 }; // the last press's rolling code, which its release keeps
    // When ratgdo's last TTC_GET_STATE went out. All 32 bits: 16 would repeat every 65.5 s and take
    // an opener check that lands on a repeat for ratgdo's own query passed on, leaving it unanswered
    uint32_t ttc_query_sent_ms_ { 0 };
    // When the last TTC_COUNTDOWN arrived, with bit 0 set; 0 before any
    uint32_t ttc_countdown_ms_ { 0 };
    CommandQueue queue_;
    uint16_t ttc_limit_seconds_ { 0 }; // what a limit request sends: one of the select's times, 0 for Off
    DoorFlags door_flags_ { };
};

} // namespace esphome::ratgdo::secplus2

#endif // PROTOCOL_SECPLUSV2
