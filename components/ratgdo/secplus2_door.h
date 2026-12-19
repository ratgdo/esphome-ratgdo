#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "ratgdo_state.h"
#include "secplus2_command_queue.h"

#include <cstdint>

namespace esphome::ratgdo::secplus2 {

// The door commands, outgoing command queue, sync queries and status decoding of Secplus2, split
// out so unit tests can build them against a fake host instead of ESPHome, as DoorControl is for
// RATGDOComponent. Host is the class that derives from this one (CRTP): Secplus2 on the device. The
// definitions are in secplus2_door_impl.h, compiled once in secplus2.cpp.
//
// Every command goes in through queue_command() and out one packet at a time, at least
// TX_MIN_GAP_MS apart. A packet is encoded with the rolling code when it is transmitted, so codes
// go out in send order. A door press is followed by its release one gap later, with the press's
// code; nothing else is sent in between, and a press already sent is never cancelled. Door
// commands go ahead of the other kinds; the rest go out in the order queued.
//
// A newer absolute door, light or lock command (not a toggle) replaces the queued ones of its type;
// a toggle cancels a queued toggle of its type, and queues behind an absolute one. A query is not
// queued again while an identical one waits at the tail. A door, light or lock command that waits
// longer than MAX_ACTION_WAIT_MS is dropped. Queued commands carry no callbacks.
template <typename Host>
class Secplus2Door {
public:
    // toggle_closes: a TOGGLE sent for a Close, on openers that ignore CLOSE. It replaces queued
    // door commands as a CLOSE would, rather than cancelling a queued toggle
    void door_action(DoorAction action, bool toggle_closes = false);
    // Drops the door commands not yet sent; true if there were any. DoorControl's Stop at rest
    // calls it, so a Stop always calls off a move that has not gone out yet.
    bool cancel_queued_door_commands();
    // Which way a door press sent and not yet answered by a STATUS moves the door: OPENING or
    // CLOSING, else UNKNOWN. DoorControl goes by it until the door reports moving
    DoorState door_press_in_flight() const;

    // From one packet to the next, and from a press to its release. The press to release and learn
    // steps were already 150 ms apart; the ratgdo firmware spaces its whole send queue the same
    static constexpr uint32_t TX_MIN_GAP_MS = 150;
    // After a door press goes out, how long the same press counts as a repeat while the door has
    // not reported a state since. The opener reports within a few hundred ms; DoorControl's own
    // retries come later than this
    static constexpr uint32_t DOOR_REPORT_WAIT_MS = 1000;
    // How long a door, light or lock command may wait to go out, and when to warn about a busy line
    static constexpr uint16_t MAX_ACTION_WAIT_MS = CommandQueue::MAX_WAIT_MS;
    // How long a sent door press counts as in flight without a STATUS: the opener answers in
    // about 1.1 s, and DoorControl's pending action expires at 2 s
    static constexpr uint16_t PRESS_ANSWER_WAIT_MS = 1500;
    // The rolling code counter is saved to flash only now and then (at most once per preferences
    // flash_write_interval, 1min in base.yaml), so after a crash it can be behind codes the opener
    // already accepted, and the opener then ignores us. A sync the opener leaves unanswered jumps
    // the counter ahead by this much once (see sync_pass()); 60 covers any realistic burst of
    // commands between two saves
    static constexpr uint8_t MAX_CODES_WITHOUT_FLASH_WRITE = 60;

    // Secplus2::sync() calls this before its first sync_pass()
    void sync_started() { this->queue_flags_.sync_retry = this->queue_flags_.sync_code_jumped = false; }
    // An OPENINGS or PAIRED_DEVICES reply; a STATUS counts too (status_received())
    void sync_reply_received() { this->queue_flags_.sync_answered = true; }

protected:
    // The door, light, lock, obstruction and learn states in a STATUS packet
    void status_received(const Command& cmd);

    // The only way a command goes out: it is queued, and loop() sends it
    void queue_command(const Command& cmd, bool toggle_closes = false);
    void query_status() { this->queue_command(CommandType::GET_STATUS); }
    void query_openings() { this->queue_command(CommandType::GET_OPENINGS); }
    void query_paired_devices(PairedDevice kind);
    // All kinds, ALL to ACCESSORY
    void query_paired_devices();
    // The commands each sequence queues: the clears or learn presses, then the read-backs
    static constexpr uint8_t CLEAR_ONE_KIND_COMMANDS = 3; // the clear, a status and its count
    static constexpr uint8_t CLEAR_ALL_COMMANDS = 10; // four clears, a status and five counts
    static constexpr uint8_t LEARN_COMMANDS = 3; // two learn packets and a status
    void clear_paired_devices(PairedDevice kind);
    void activate_learn();
    void inactivate_learn();

    // One sync pass: queues a query for every value still unknown (door state, openings, then the
    // paired device counts ALL to ACCESSORY); false once all are known. A retry with no answer
    // since the last pass moves the rolling code on first, once per sync.
    bool sync_pass();
    // Asks for a paired device count the opener has not reported yet; true if it is known
    bool sync_paired_(uint8_t count, PairedDevice kind);

    // Sends the next packet once the gap since the last one has passed. False when it sent one or
    // found the line busy: either way the loop pass has done its blocking work and leaves reading
    // to the next. now is millis(), read once by the caller
    bool transmit_queued(uint32_t now);
    // A packet is waiting to go out: the queue, or a release
    bool has_queued_packet() const { return !this->queue_.empty() || this->press_.release_pending; }
    // Runs DoorControl's hooks for what the queue removed, and reads back a dropped light or lock
    void apply_(CommandQueue::Change change, uint16_t now);

    Host* host_() { return static_cast<Host*>(this); }

    bool repeats_sent_press_(const Command& cmd, bool toggle_closes, uint32_t now) const;
    void refresh_status_(uint16_t queued_ms);
    void line_busy_(uint32_t now);
    void line_free_();

    // The last door press sent: its release goes out next with its code, and the same press is a
    // repeat until a STATUS shows its result
    struct SentPress {
        uint32_t code;
        uint32_t ms;
        uint8_t nibble;
        DoorState door_state; // when it went out
        bool toggle_closes : 1;
        bool release_pending : 1;
        bool unanswered : 1;
    };
    // Whether the last attempt found the line busy, since when, and whether that was warned about
    struct Line {
        uint32_t busy_since_ms;
        bool busy_now : 1;
        bool warned : 1;
    };
    struct Flags {
        bool status_refresh_pending : 1; // a light or lock command was dropped from a full queue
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
