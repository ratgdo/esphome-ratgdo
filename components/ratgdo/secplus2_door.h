#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "ratgdo_state.h"
#include "secplus2_command_queue.h"

#include <cstdint>

namespace esphome::ratgdo::secplus2 {

// TTC state queries: an unanswered one goes again this often, this many times in all. Openers
// without TTC never answer, so nothing waits on them. A sync's queries and a hold request's share one
// timer: sync asks only while the state is unknown, and a request needs an enabled state.
static constexpr uint32_t TTC_QUERY_RETRY_MS = 5000;
static constexpr uint8_t TTC_QUERY_TRIES = 3;
// After a hold toggle went out the state is asked for this soon (and retried as above) until it
// shows the request, so the switch does not wait up to 25s for the opener's own report
static constexpr uint32_t TTC_TOGGLE_QUERY_MS = 1500;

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
    // query while it is unknown, retried on its own timer
    void sync_ttc_state()
    {
        if (*this->parent_()->ttc_state == TtcState::TTC_UNKNOWN) {
            this->query_ttc_state(TTC_QUERY_TRIES);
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
    // A TTC_STATE broadcast or reply
    void ttc_state_received(const Command& cmd);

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
    // DoorControl's hook for a door command the queue removed (what CommandQueue returns)
    void apply_(DoorAction removed);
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

    void query_ttc_() { this->queue_command(Command(CommandType::TTC_GET_STATE, 1)); }
    // Queries the TTC state, again every TTC_QUERY_RETRY_MS until ttc_state_received() ends it or the
    // tries run out: a sync's while the state is unknown, or a hold request's before and after its toggle
    void query_ttc_state(uint8_t tries);
    // Whether the state shows the requested hold
    bool ttc_shows_request_(TtcState state) const { return ttc_is_holding(state) == this->door_flags_.ttc_hold_requested; }
    // Ends the request; end_ttc_request_() also publishes the reported state again
    void clear_ttc_request_();
    void end_ttc_request_();
    // Logs and returns false unless TTC is enabled
    static bool ttc_enabled_or_warn_(TtcState state);
    void queue_ttc_toggle_();

    // A hold request's progress
    enum class TtcPhase : uint8_t {
        IDLE, // no request
        QUERYING, // its query is queued: a TTC_STATE now decides nothing
        AWAITING_STATE, // its query went out: the next TTC_STATE decides the toggle
        TOGGLE_QUEUED, // its toggle is queued, not yet sent
        TOGGLE_SENT, // its toggle went out: TTC_STATE reports confirm it
    };

    // Two bytes of flags, with the last press's DoorAction
    struct DoorFlags {
        bool release_pending : 1; // a press went out (press_code_, press_nibble): its release is next
        bool line_busy : 1; // the line is busy since line_busy_since_ms_, for the 10 s flush
        bool sync_probe_unanswered : 1; // a sync query went out at sync_probe_ms_ and no reply came since
        bool sync_settled : 1; // this sync got a reply or moved the rolling code on: no jump now
        bool collision_logged : 1; // this wait for the line logged its first collision
        TtcPhase ttc_phase : 3;
        uint8_t press_nibble : 4; // the last press's DoorAction, for its release
        bool ttc_hold_requested : 1; // what the hold request asks for
        bool ttc_state_seen : 1; // a TTC_STATE arrived since its toggle went out
    };

    // Largest first, so no padding is left between them
    uint32_t last_tx_ms_ { 0 };
    uint32_t sync_probe_ms_ { 0 };
    uint32_t line_busy_since_ms_ { 0 };
    uint32_t press_code_ { 0 }; // the last press's rolling code, which its release keeps
    CommandQueue queue_;
    DoorFlags door_flags_ { };
};

} // namespace esphome::ratgdo::secplus2

#endif // PROTOCOL_SECPLUSV2
