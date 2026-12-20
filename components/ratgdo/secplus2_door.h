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
    // An OPENINGS or PAIRED_DEVICES reply; status_received() counts a STATUS. An opener that
    // answers once in a sync accepts the code: no jump for the rest of it. Only once a query went
    // out: a STATUS sent on its own before then says nothing of the code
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

    // Sends the next packet once the gap has passed; only with one queued (has_queued_packet()).
    // False when it sent one or found the line busy, so the pass leaves reading to the next one
    bool transmit_queued(uint32_t now);
    // loop()'s send, with rx when a packet is buffered: that is read first, as a STATUS in it can
    // change what goes out, but a press's release goes ahead of it. A wait to read counts toward
    // the stuck-line flush, as reception that never pauses keeps the line busy. True if the pass
    // may read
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
    void apply_(bool door_removed);
    bool fits_(size_t packets);
    static constexpr size_t LEARN_PACKETS = 3; // two LEARN and the status
    static constexpr size_t CLEAR_ALL_PACKETS = 10; // four clears, the status and five counts
    static constexpr size_t CLEAR_ONE_PACKETS = 3; // one clear, the status and its count

    Host* host_() { return static_cast<Host*>(this); }
    const Host* host_() const { return static_cast<const Host*>(this); }
    // The RATGDOComponent the protocol reports to (RATGDOComponent itself in the tests' harness)
    auto* parent_() { return this->host_()->ratgdo_; }

    void line_busy_(uint32_t now);

    // One byte of flags
    struct DoorFlags {
        bool release_pending : 1; // a press went out (press_code_, press_nibble_): its release is next
        bool line_busy : 1; // the line is busy since line_busy_since_ms_, for the 10 s flush
        bool sync_probe_unanswered : 1; // a query went out at sync_probe_ms_ and no reply came since
        bool sync_settled : 1; // this sync got a reply or moved the rolling code on: no jump now
        bool collision_logged : 1; // this wait for the line logged its first collision
    };

    // Largest first, so no padding is left between them
    uint32_t last_tx_ms_ { 0 };
    uint32_t sync_probe_ms_ { 0 };
    uint32_t line_busy_since_ms_ { 0 };
    uint32_t press_code_ { 0 }; // the last press's rolling code, which its release keeps
    CommandQueue queue_;
    uint8_t press_nibble_ { 0 }; // the last press's DoorAction, for its release
    DoorFlags door_flags_ { };
};

} // namespace esphome::ratgdo::secplus2

#endif // PROTOCOL_SECPLUSV2
