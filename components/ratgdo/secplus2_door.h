#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "ratgdo_state.h"
#include "secplus2_command_queue.h"

#include <cstdint>

namespace esphome::ratgdo::secplus2 {

// Secplus2's door commands, sending, sync and status decoding, split out so the host tests can build
// them against a fake Host (CRTP; Secplus2 on the device). Definitions are in secplus2_door_impl.h.
//
// Commands go through a CommandQueue and out one packet per loop() pass, TX_MIN_GAP_MS apart, with
// the rolling code taken as each packet goes out. A door press's release is always the next packet,
// with the press's code.
template <typename Host>
class Secplus2Door {
public:
    // toggle_closes: a TOGGLE sent for a Close, on openers that ignore CLOSE
    void door_action(DoorAction action, bool toggle_closes = false);
    // Drops the door commands not yet sent; true if there were any
    bool cancel_queued_door_commands();
    // A door press, STOP included, sent at most PRESS_ANSWER_WAIT_MS ago and not answered by a STATUS
    bool door_press_unanswered() const;
    // A door state from a STATUS, before DoorControl gets it: answers the last press if it changed
    void door_state_reported(DoorState door_state);
    // OPENING or CLOSING while a sent door press has no STATUS answering it, else UNKNOWN
    DoorState door_press_in_flight() const;

    // Between any two packets, as the ratgdo firmware spaces its sends; the opener misses closer ones
    static constexpr uint32_t TX_MIN_GAP_MS = 150;
    // How long the same door press, unanswered, counts as a repeat
    static constexpr uint32_t DOOR_REPORT_WAIT_MS = 1000;
    // When to warn about a busy line
    static constexpr uint16_t MAX_ACTION_WAIT_MS = CommandQueue::MAX_WAIT_MS;
    // A press is in flight this long at most: the opener answers in about 1.1 s, and DoorControl's
    // pending action expires at 2 s
    static constexpr uint16_t PRESS_ANSWER_WAIT_MS = 1500;
    // Codes that can go out between two flash saves of the counter (flash_write_interval 1min)
    static constexpr uint8_t MAX_CODES_WITHOUT_FLASH_WRITE = 60;

    // Secplus2::sync() calls this before its first sync_pass()
    void sync_started() { this->queue_flags_.sync_retry = this->queue_flags_.sync_code_jumped = false; }
    // An OPENINGS or PAIRED_DEVICES reply; status_received() counts a STATUS
    void sync_reply_received() { this->queue_flags_.sync_answered = true; }

protected:
    // The door, light, lock, obstruction and learn states in a STATUS packet
    void status_received(const Command& cmd);

    // The only way a command goes out
    void queue_command(const Command& cmd, bool toggle_closes = false);
    void query_status() { this->queue_command(CommandType::GET_STATUS); }
    void query_openings() { this->queue_command(CommandType::GET_OPENINGS); }
    void query_paired_devices(PairedDevice kind);
    // All kinds, ALL to ACCESSORY
    void query_paired_devices();
    static constexpr uint8_t CLEAR_ONE_KIND_COMMANDS = 3; // the clear, a status and its count
    static constexpr uint8_t CLEAR_ALL_COMMANDS = 10; // four clears, a status and five counts
    static constexpr uint8_t LEARN_COMMANDS = 3; // two learn packets and a status
    void clear_paired_devices(PairedDevice kind);
    void activate_learn();
    void inactivate_learn();

    // Queues a query for every value still unknown; false once all are known
    bool sync_pass();
    // True if the count is known; otherwise queries it
    bool sync_paired_(uint8_t count, PairedDevice kind);

    // Sends the next packet once the gap has passed. False when it sent one or found the line busy,
    // so the pass leaves reading to the next one
    bool transmit_queued(uint32_t now);

    bool has_queued_packet() const { return !this->queue_.empty() || this->press_.release_pending; }
    // DoorControl's hooks and the status read-back for what the queue removed
    void apply_(CommandQueue::Change change, uint16_t now);

    Host* host_() { return static_cast<Host*>(this); }
    const Host* host_() const { return static_cast<const Host*>(this); }

    bool repeats_sent_press_(const Command& cmd, bool toggle_closes, uint32_t now) const;
    void refresh_status_(uint16_t queued_ms);
    void line_busy_(uint32_t now);
    void line_free_();

    // The last door press sent, for its release and the repeat and in-flight checks
    struct SentPress {
        uint32_t code;
        uint32_t ms;
        uint8_t nibble;
        DoorState door_state; // when it went out
        bool toggle_closes : 1;
        bool release_pending : 1;
        bool unanswered : 1;
    };
    // The busy line, for the 5 s warning
    struct Line {
        uint32_t busy_since_ms;
        bool busy_now : 1;
        bool warned : 1;
    };
    struct Flags {
        bool status_refresh_pending : 1; // read a dropped light or lock back once a slot frees
        bool sync_retry : 1; // a pass of this sync already ran
        bool sync_answered : 1; // the opener replied since the last sync pass
        bool sync_code_jumped : 1; // this sync moved the rolling code on
    };

    uint32_t last_tx_ms_ { 0 };
    SentPress press_ { };
    Line line_ { };
    CommandQueue queue_;
    Flags queue_flags_ { };
};

} // namespace esphome::ratgdo::secplus2

#endif // PROTOCOL_SECPLUSV2
