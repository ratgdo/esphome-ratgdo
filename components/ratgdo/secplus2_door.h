#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "door_control.h"
#include "ratgdo_state.h"
#include "secplus2_command_queue.h"

#include <cstdint>

namespace esphome::ratgdo::secplus2 {

// The last door press sent, until a report answers it (Secplus2Door::door_press_sent()); the host
// keeps it as door_press_
struct DoorPressSent {
    uint32_t ms; // when it went out
    DoorState before; // the reported door state then
    DoorState direction; // where it sends the door (press_direction_())
    bool unanswered; // no report has shown its effect yet
};
static_assert(sizeof(DoorPressSent) == 8, "a 32-bit stamp, three bytes and padding");

// Secplus2's commands, sending, sync and status decoding, split out for the host tests (CRTP; Secplus2
// on the device; definitions in secplus2_door_impl.h). Commands go out of a CommandQueue one packet
// per loop() pass, TX_MIN_GAP_MS apart; a press's release is always next, with the press's code.
// The Host's hooks: packet_due(cmd) (false drops a queued packet about to go out), packet_sent(cmd)
// and queue_flushed().
template <typename Host>
class Secplus2Door {
public:
    // A Close is queued as CLOSE: door_press_due() picks its TOGGLE fallback as it goes out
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

    // DoorControl hooks: what DoorControl's shared code asks the protocol (door_control.h)
    // A press that sends nothing leaves nothing under way to drop
    void door_press_skipped() { }
    // No OPEN or CLOSE input of its own: presses are packets
    static constexpr bool has_output_for(DoorAction) { return false; }
    // A Close is queued as CLOSE, and door_press_due() picks its TOGGLE fallback as it goes out
    static constexpr bool CLOSE_FALLBACK_AS_SENT = true;
    // door_press_sent() tells DoorControl when a press goes out (door_sent_())
    static constexpr bool REPORTS_PRESS_SENT = true;
    // The wait behind a STOP starts when the STOP goes out (door_press_sent()): a busy line can hold it
    static constexpr bool STOP_WAIT_FROM_SEND = true;
    // How long a press counts as unanswered: a press and a STOP behind it take up to 2.2 s
    static constexpr uint32_t PRESS_ANSWER_WAIT_MS = 2500;
    // How long what waits behind a STOP waits for the door to rest: past the STOP's answer window
    static constexpr uint32_t STOP_ANSWER_WAIT_MS = PRESS_ANSWER_WAIT_MS + 500;
    // The opener reports a door that stopped mid-travel
    static constexpr bool REPORTS_STOPS = true;
    // An opener stopped at the closed limit before its motor started answers STOPPED there until
    // the next press: DoorControl marks whether the door was seen leaving CLOSED (flags_.closed_mark)
    // and shows that STOPPED as CLOSED
    static constexpr bool CLOSED_MARK = true;
    // Each press sent is matched to the report that answers it (definitions in secplus2_press_impl.h,
    // compiled with DoorControl's by ratgdo.cpp). A door press, STOP included, sent at most
    // PRESS_ANSWER_WAIT_MS ago that no report answered yet
    template <typename Door>
    static bool press_unanswered(Door& door);
    // The door state DoorControl acts on: an unanswered press's direction goes ahead of the report
    template <typename Door>
    [[gnu::always_inline]] static inline DoorState door_state_ahead(Door& door);
    // A door state arrived (from_opener false: the encoder count's): a pending read of an end only
    // the encoder showed is called off, and the opener's own report may answer the last press
    template <typename Door>
    [[gnu::always_inline]] static inline void door_state_received(Door& door, DoorState door_state, bool from_opener);
    // On encoder boards, an end the encoder shows that the opener did not report: the status is
    // read CONFIRM_STATE_MS later, unless a report comes first
    template <typename Door>
    static void encoder_end_inferred(Door& door, DoorState state);
    // Long enough for the opener's answer to a query, or its own report, to land first
    static constexpr uint32_t CONFIRM_STATE_MS = 3000;
    // No dry contact multi-press planning: DoorControl sends the command, and nothing is run again
    template <typename Door>
    static constexpr bool multi_press(Door&, DoorAction, DoorAction) { return false; }
    template <typename Door>
    static void cancel_rerun(Door&) { }
    template <typename Door>
    static constexpr bool move_press_reverses(Door&, float, float) { return false; }
    template <typename Door>
    static constexpr bool stop_press_reversed(Door&, DoorState, DoorPending) { return false; }
    // Nothing of dry contact's: the opener reports its stops, and there is no press direction to
    // keep for the encoder
    template <typename Door>
    static constexpr bool stop_wait_on_encoder(Door&, uint32_t&) { return false; }
    template <typename Door>
    static void correction_dir_set(Door&) { }
    template <typename Door>
    static void press_called_off_moving(Door&) { }
    template <typename Door>
    static constexpr bool close_after_stop(Door&) { return false; }
    template <typename Door>
    static void encoder_move_started(Door&) { }
    template <typename Door>
    static void encoder_stopped(Door&) { }
    // The opener's reports teach the encoder's direction (set_resolved_door_state())
    static constexpr bool LEARNS_ENCODER_DIRECTION = true;
    // ... saved with the calibration once learned or changed (flipped), so the next boot knows
    // which end is closed; definitions in secplus2_press_impl.h
    template <typename Door>
    [[gnu::always_inline]] static inline void encoder_direction_learned(Door& door, bool flipped);
    // The direction is known (learned now or before the boot), so encoder_save_() saves it
    template <typename Door>
    static bool encoder_direction_known(Door& door) { return door.flags_.enc_dir_known; }
    template <typename Door>
    [[gnu::always_inline]] static inline void encoder_direction_loaded(Door& door, uint8_t min_calibrated);
    // The calibrated count is more than a step from the closed end (encoder_apply_state()'s
    // tolerance); false while the direction is not known, which end is closed being a guess
    template <typename Door>
    static bool encoder_off_the_bottom(Door& door);
    // The opener reports its own ends; the encoder's count only once manual operation latched
    template <typename Door>
    static bool encoder_owns_ends(Door& door) { return *door.manually_operated_state == ManuallyOperatedState::YES; }
    // ... and only a calibrated count reports motion
    template <typename Door>
    static constexpr bool encoder_reports_motion(Door&, bool calibrated) { return calibrated; }
    // No encoder state is taken before the opener's; a move's times are when its states arrive
    template <typename Door>
    static void encoder_state_first(Door&, DoorState) { }
    template <typename Door>
    static constexpr uint32_t move_arrived_ms(Door&, uint32_t now) { return now; }
    template <typename Door>
    static constexpr uint32_t move_started_ms(Door&, uint32_t now) { return now; }
    template <typename Door>
    static constexpr bool move_first_steps(Door&) { return false; }
    // A Toggle drops what was pending
    template <typename Door>
    static constexpr bool toggle_pending(Door&) { return false; }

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
    // A reply to a sync query: the opener accepts the code, so no jump for the rest of the sync
    void sync_reply_received()
    {
        this->door_flags_.sync_settled |= this->door_flags_.sync_probe_unanswered;
        this->door_flags_.sync_probe_unanswered = false;
    }

protected:
    // The door press about to go out: a Close becomes its TOGGLE fallback without obstruction
    // sensors, or UNKNOWN (dropped) where it would open or stop the door
    template <typename Door>
    static DoorAction door_press_due(Door& door, DoorAction action);
    // A door press transmitted, as door_press_due() gave it: recorded until a report answers it
    template <typename Door>
    static void door_press_sent(Door& door, DoorAction action, uint32_t now);
    // Where a press sends a door headed `from`; UNKNOWN for a Toggle that can go either way. Few
    // callers, inlined into them: a function costs more flash
    [[gnu::always_inline]] static inline DoorState press_direction_(DoorAction action, DoorState from);
    // Whether a state the opener reported answers the last press
    template <typename Door>
    [[gnu::always_inline]] static inline void press_answered_(Door& door, DoorState door_state);

    // The door, light, lock, obstruction and learn states in a STATUS packet
    void status_received(const Command& cmd);
    // An OPENINGS or PAIRED_DEVICES reply, which a sync waits for
    void count_received(const Command& cmd);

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
    bool door_command_in_flight_() const { return this->queue_.has_door() || this->door_flags_.release_pending; }
    // A door command waits: DoorControl's, one queued, or a press's release
    bool door_busy() { return this->parent_()->door_command_pending() || this->door_command_in_flight_(); }
    // DoorControl's hook for a door command the queue removed (what CommandQueue returns)
    void apply_(DoorAction removed);
    void clear_line_busy_if_idle_()
    {
        if (!this->has_queued_packet()) {
            this->door_flags_.line_busy = false;
        }
    }
    void drop_queued_(CommandType type)
    {
        this->queue_.remove(type);
        this->clear_line_busy_if_idle_();
    }
    bool fits_(size_t packets);
    static constexpr size_t LEARN_PACKETS = 3; // two LEARN and the status
    static constexpr size_t CLEAR_ALL_PACKETS = 10; // four clears, the status and five counts
    static constexpr size_t CLEAR_ONE_PACKETS = 3; // one clear, the status and its count

    Host* host_() { return static_cast<Host*>(this); }
    // The RATGDOComponent the protocol reports to (RATGDOComponent itself in the tests' harness)
    auto* parent_() { return this->host_()->ratgdo_; }

    void line_busy_(uint32_t now);

    // Whether the next queued packet is still wanted (false: dropped); a door press gets DoorControl's action
    bool send_due_(Command& cmd, uint8_t& intent);
    // Two bytes of flags
    struct DoorFlags {
        uint8_t press_nibble : 4; // the last press's DoorAction, for its release
        bool release_pending : 1; // a press went out (press_code_, press_nibble): its release is next
        bool line_busy : 1; // the line is busy since line_busy_since_ms_, for the 10 s flush
        bool sync_probe_unanswered : 1; // a sync query went out at sync_probe_ms_ and no reply came since
        bool sync_settled : 1; // this sync got a reply or moved the rolling code on: no jump now
        bool collision_logged : 1; // this wait for the line logged its first collision
    };
    static_assert(sizeof(DoorFlags) == 2, "DoorFlags packs into two bytes");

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
