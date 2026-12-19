#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "ratgdo_state.h"
#include "secplus2_command_queue.h"

#include <cstdint>

namespace esphome::ratgdo::secplus2 {

// Secplus2's door commands, sending, sync and status decoding, split out so the host tests can build
// them against a fake Host (CRTP; Secplus2 on the device). Definitions are in secplus2_door_impl.h.
//
// Commands go through a CommandQueue, the door's first, and out one packet per loop() pass, TX_MIN_GAP_MS apart, with
// the rolling code taken as each packet goes out. A door press's release is always the next packet,
// with the press's code.
template <typename Host>
class Secplus2Door {
public:
    // intent: which way it means to move the door; a TOGGLE for a Close is CLOSING
    void door_action(DoorAction action, DoorIntent intent = DoorIntent::UNKNOWN);
    // Drops the door commands not yet sent; true if there were any
    bool cancel_queued_door_commands();
    // A door command waits to go out
    bool door_command_queued() const { return this->queue_.has_door(); }
    // The door command was pressed more than DOOR_MAX_WAIT_MS ago
    bool door_command_late(uint32_t now) const { return ms_since(this->doors_queued_ms_, now) > DOOR_MAX_WAIT_MS; }
    // DoorControl's repeat of a press already sent: it replaces the door commands queued since
    void replace_queued_door_commands() { this->apply_(this->queue_.replace_door()); }

    // Between any two packets, as the ratgdo firmware spaces its sends; the opener misses closer ones
    static constexpr uint32_t TX_MIN_GAP_MS = 150;
    // A door command other than STOP, or a lock command, not sent by then is dropped; the light and
    // queries wait as long as needed
    static constexpr uint32_t DOOR_MAX_WAIT_MS = 5000;
    // A STOP waits longer, but not for a line busy for minutes: it could stop a door started since
    static constexpr uint32_t STOP_MAX_WAIT_MS = 30000;
    // When to warn about a busy line, as main does
    static constexpr uint16_t LINE_BUSY_WARN_MS = 5000;
    // A sync query unanswered this long counts as unanswered: the opener answers in about 1.1 s
    static constexpr uint16_t SYNC_ANSWER_WAIT_MS = 1500;
    // Codes that can go out between two flash saves of the counter (flash_write_interval 1min)
    static constexpr uint8_t MAX_CODES_WITHOUT_FLASH_WRITE = 60;

    // Secplus2::sync() calls this before its first sync_pass()
    void sync_started() { this->door_flags_.sync_probe_unanswered = this->door_flags_.sync_settled = false; }
    // An OPENINGS or PAIRED_DEVICES reply; status_received() counts a STATUS. An opener that
    // answers once in a sync accepts the code: no jump for the rest of it
    void sync_reply_received()
    {
        this->door_flags_.sync_probe_unanswered = false;
        this->door_flags_.sync_settled = true;
    }

protected:
    // The door, light, lock, obstruction and learn states in a STATUS packet
    void status_received(const Command& cmd);

    // The only way a command goes out
    void queue_command(const Command& cmd, DoorIntent intent = DoorIntent::UNKNOWN);
    void query_status() { this->queue_command(CommandType::GET_STATUS); }
    void query_openings() { this->queue_command(CommandType::GET_OPENINGS); }
    void query_paired_devices(PairedDevice kind);
    // All kinds, ALL to ACCESSORY
    void query_paired_devices();
    void clear_paired_devices(PairedDevice kind);
    void activate_learn();
    void inactivate_learn();

    // Queues a query for every value still unknown; false once all are known
    bool sync_pass();
    // True if the count is known; otherwise queries it
    bool sync_paired_(uint8_t count, PairedDevice kind);

    // Sends the next packet once the gap has passed; only with one queued (has_queued_packet()).
    // False when it sent one or found the line busy, so the pass leaves reading to the next one
    bool transmit_queued(uint32_t now);
    // loop()'s send, with rx when a packet is buffered: that is read first, as a STATUS in it can
    // change what goes out, but a press's release goes ahead of it. True if the pass may read
    bool send_pass_(uint32_t now, bool rx)
    {
        if (!this->has_queued_packet() || (rx && !this->door_flags_.release_pending)) {
            return true;
        }
        return this->transmit_queued(now);
    }

    bool has_queued_packet() const { return !this->queue_.empty() || this->door_flags_.release_pending; }
    // DoorControl's hooks for the door commands the queue removed (CommandQueue's mask)
    void apply_(uint8_t change);
    bool fits_(size_t packets);
    static constexpr size_t LEARN_PACKETS = 3; // two LEARN and the status

    Host* host_() { return static_cast<Host*>(this); }
    const Host* host_() const { return static_cast<const Host*>(this); }

    void line_busy_(uint32_t now);
    void line_free_();

    // One byte of flags
    struct DoorFlags {
        bool release_pending : 1; // a press went out (press_code_, press_nibble_): its release is next
        bool lock_queued : 1; // one may still be: a lock command was queued at locks_queued_ms_
        bool line_busy : 1; // the line is busy since line_busy_since_ms_, for the 5 s warning
        bool line_warned : 1;
        bool sync_probe_unanswered : 1; // a query went out at sync_probe_ms_ and no reply came since
        bool sync_settled : 1; // this sync got a reply or moved the rolling code on: no jump now
    };

    // Largest first, so no padding is left between them
    uint32_t last_tx_ms_ { 0 };
    uint32_t sync_probe_ms_ { 0 };
    uint32_t doors_queued_ms_ { 0 }; // when the latest door command was queued
    uint32_t locks_queued_ms_ { 0 }; // when the latest lock command was queued
    uint32_t line_busy_since_ms_ { 0 };
    uint32_t press_code_ { 0 }; // the last press's rolling code, which its release keeps
    CommandQueue queue_;
    uint8_t press_nibble_ { 0 }; // the last press's DoorAction, for its release
    DoorFlags door_flags_ { };
};

} // namespace esphome::ratgdo::secplus2

#endif // PROTOCOL_SECPLUSV2
