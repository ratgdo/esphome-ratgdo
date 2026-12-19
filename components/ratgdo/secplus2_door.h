#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "ratgdo_state.h"

#include <cstdint>
#include <utility>

namespace esphome::ratgdo::secplus2 {

ENUM_SPARSE(CommandType, uint16_t,
    (UNKNOWN, 0x000),
    (GET_STATUS, 0x080),
    (STATUS, 0x081),
    (OBST_1, 0x084), // sent when an obstruction happens?
    (OBST_2, 0x085), // sent when an obstruction happens?
    (BATTERY_STATUS, 0x09d),
    (TTC_GET_STATE, 0x0a0),
    (TTC_STATE, 0x0a1), // byte1 is a TtcState

    (LEARN, 0x181),
    (LOCK, 0x18c),
    (DOOR_ACTION, 0x280),
    (LIGHT, 0x281),
    (MOTOR_ON, 0x284),
    (MOTION, 0x285),

    (GET_PAIRED_DEVICES, 0x307), // nibble 0 for total, 1 wireless, 2 keypads, 3 wall, 4 accessories.
    (PAIRED_DEVICES, 0x308), // byte2 holds number of paired devices
    (CLEAR_PAIRED_DEVICES, 0x30D), // nibble 0 to clear remotes, 1 keypads, 2 wall, 3 accessories (offset from above)

    (LEARN_1, 0x391),
    (PING, 0x392),
    (PING_RESP, 0x393),

    (PAIR_2, 0x400),
    (PAIR_2_RESP, 0x401),
    (SET_TTC, 0x402), // ttc_in_seconds = (byte1<<8)+byte2
    (TTC_ACTION, 0x408), // byte1 4 toggles hold, 5 disables TTC
    (TTC, 0x40a), // Time to close
    (GET_OPENINGS, 0x48b),
    (OPENINGS, 0x48c), // openings = (byte1<<8)+byte2
)

inline bool operator==(const uint16_t cmd_i, const CommandType& cmd_e) { return cmd_i == static_cast<uint16_t>(cmd_e); }
inline bool operator==(const CommandType& cmd_e, const uint16_t cmd_i) { return cmd_i == static_cast<uint16_t>(cmd_e); }

enum class IncrementRollingCode {
    NO,
    YES,
};

struct Command {
    CommandType type;
    uint8_t nibble;
    uint8_t byte1;
    uint8_t byte2;

    Command()
        : type(CommandType::UNKNOWN)
    {
    }
    Command(CommandType type_, uint8_t nibble_ = 0, uint8_t byte1_ = 0, uint8_t byte2_ = 0)
        : type(type_)
        , nibble(nibble_)
        , byte1(byte1_)
        , byte2(byte2_)
    {
    }
};

// TTC state queries: an unanswered one goes again this often, this many times in all. Openers
// without TTC never answer, so nothing waits on them.
static constexpr uint32_t TTC_QUERY_RETRY_MS = 5000;
static constexpr uint8_t TTC_QUERY_TRIES = 3;
// After a hold toggle went out the state is asked for this soon (and retried as above) until it
// shows the request, so the switch does not wait up to 25s for the opener's own report
static constexpr uint32_t TTC_TOGGLE_QUERY_MS = 1500;
// A TTC packet due between a door press and its release waits this long and tries again
static constexpr uint32_t TTC_DEFER_MS = 50;

// The door commands, status decoding and TTC hold requests of Secplus2, split out so unit tests can build them
// against a fake host instead of ESPHome, as DoorControl is for RATGDOComponent. Host is the class
// that derives from this one (CRTP): Secplus2 on the device. The state still lives in Host. The
// definitions are in secplus2_door_impl.h, compiled once in secplus2.cpp.
template <typename Host>
class Secplus2Door {
public:
    void door_action(DoorAction action);
    // The hold switch: toggles hold, as the wall control's HOLD/REL key does, when the reported state
    // differs from the request and is one the opener acts on, in a fresh reply to a state query. One
    // request at a time: others are refused until it is confirmed or given up on.
    void set_ttc_hold(bool hold);

protected:
    // Each sync() pass: the first asks for the TTC state while it is unknown. Not every Security+ 2.0
    // opener has TTC, so the sync does not wait for it, and later passes leave the retries alone.
    void sync_ttc_state(uint8_t sync_try);
    void query_ttc_state(uint8_t tries = TTC_QUERY_TRIES);
    // Whether TTC is enabled and the reported state differs from the request (logs if not enabled)
    bool ttc_toggle_needed();
    // Whether the state shows the requested hold
    bool ttc_shows_request(TtcState state) { return (state == TtcState::TTC_ENABLED_HOLDING) == this->host_()->flags_.ttc_hold_requested; }
    // Ends the outstanding toggle; end_ttc_toggle() also publishes the reported state again
    void clear_ttc_toggle();
    void end_ttc_toggle();
    // Logs and returns false unless TTC is enabled
    bool ttc_enabled_or_warn(TtcState state);
    // A door press goes out without advancing the rolling code and its release, 150 ms later, uses
    // the same one; a TTC packet sent between them would advance it, so it waits for the release.
    // Sends a TTC state query unless that wait applies, and returns when to try again; tries drops
    // by one only when the query went out. decides_hold marks the reply to it as fresh.
    uint32_t send_ttc_query(uint8_t& tries, bool decides_hold);
    // Asks for a fresh state before a hold toggle
    void query_ttc_hold(uint8_t tries);
    void send_ttc_toggle();
    void confirm_ttc_hold(uint8_t tries);
    void ttc_state_received(const Command& cmd);
    void door_command(DoorAction action);
    // The door, light, lock, obstruction and learn states in a STATUS packet
    void status_received(const Command& cmd);

    template <typename F>
    void send_command(Command cmd, IncrementRollingCode increment, F&& on_sent)
    {
        // Only register the callback if the command will be accepted.
        // If transmit_pending is set the command will be dropped, and
        // a stale callback would fire when the previous pending packet
        // transmits -- executing logic (e.g. the second phase of a
        // door_command) at the wrong time.
        //
        // Register before send_command() because transmit_packet() may
        // succeed immediately and call on_command_sent_.trigger() inline.
        if (this->host_()->flags_.transmit_pending) {
            return;
        }
        this->host_()->on_command_sent_(std::forward<F>(on_sent));
        this->host_()->send_command(cmd, increment);
    }

    Host* host_() { return static_cast<Host*>(this); }
};

} // namespace esphome::ratgdo::secplus2

#endif // PROTOCOL_SECPLUSV2
