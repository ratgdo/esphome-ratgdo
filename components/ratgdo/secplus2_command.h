#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::ratgdo::secplus2 {

ENUM_SPARSE(CommandType, uint16_t,
    (UNKNOWN, 0x000),
    (GET_STATUS, 0x080),
    (STATUS, 0x081),
    (OBST_1, 0x084), // sent when an obstruction happens?
    (OBST_2, 0x085), // sent when an obstruction happens?
    (BATTERY_STATUS, 0x09d),
    (PAIR_3, 0x0a0),
    (PAIR_3_RESP, 0x0a1),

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
    (CANCEL_TTC, 0x408), // ?
    (TTC, 0x40a), // Time to close
    (GET_OPENINGS, 0x48b),
    (OPENINGS, 0x48c), // openings = (byte1<<8)+byte2
)

inline bool operator==(const uint16_t cmd_i, const CommandType& cmd_e) { return cmd_i == static_cast<uint16_t>(cmd_e); }
inline bool operator==(const CommandType& cmd_e, const uint16_t cmd_i) { return cmd_i == static_cast<uint16_t>(cmd_e); }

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
    bool operator==(const Command& other) const
    {
        return this->type == other.type && this->nibble == other.nibble && this->byte1 == other.byte1 && this->byte2 == other.byte2;
    }
};

// The nibble of a door, light or lock command that toggles instead of naming a state
static constexpr uint8_t TOGGLE_NIBBLE = static_cast<uint8_t>(DoorAction::TOGGLE);
static_assert(static_cast<uint8_t>(LightAction::TOGGLE) == TOGGLE_NIBBLE && static_cast<uint8_t>(LockAction::TOGGLE) == TOGGLE_NIBBLE,
    "door, light and lock commands share the toggle nibble");

// A door command is a button press then its release: byte1 says which, byte2 is always 1
static constexpr uint8_t DOOR_BUTTON_PRESSED = 1;
static constexpr uint8_t DOOR_BUTTON_RELEASED = 0;
static constexpr uint8_t DOOR_ACTION_BYTE2 = 1;
inline Command door_press(DoorAction action)
{
    return Command(CommandType::DOOR_ACTION, static_cast<uint8_t>(action), DOOR_BUTTON_PRESSED, DOOR_ACTION_BYTE2);
}
inline Command door_release(uint8_t action_nibble)
{
    return Command(CommandType::DOOR_ACTION, action_nibble, DOOR_BUTTON_RELEASED, DOOR_ACTION_BYTE2);
}
inline bool is_door_press(const Command& cmd) { return cmd.type == CommandType::DOOR_ACTION && cmd.byte1 == DOOR_BUTTON_PRESSED; }

// CLEAR_PAIRED_DEVICES numbers the kinds from 0 for remotes: one below PairedDevice, where 0 is ALL
inline Command clear_paired_command(PairedDevice kind)
{
    return Command(CommandType::CLEAR_PAIRED_DEVICES, static_cast<uint8_t>(kind) - static_cast<uint8_t>(PairedDevice::REMOTE));
}

// LEARN nibbles, as the wall control's learn button sends them
static constexpr uint8_t LEARN_NIBBLE_IDLE = 0;
static constexpr uint8_t LEARN_NIBBLE_ACTIVATE = 1;

// The low 16 bits of millis(), enough to time a queued command's few seconds
inline uint16_t short_ms(uint32_t ms) { return static_cast<uint16_t>(ms); }
// A stamp up to this far after now is skew between two reads of the loop time, not age
static constexpr uint16_t MAX_STAMP_SKEW_MS = 10000;
// Milliseconds from then to now, 16 or 32 bits: 0 when then is a little after now (skew); any
// other difference is the plain unsigned one, so a long idle reads as long
template <typename T>
inline T ms_since(T then, T now)
{
    const T elapsed = static_cast<T>(now - then);
    return static_cast<T>(then - now) <= MAX_STAMP_SKEW_MS ? 0 : elapsed;
}

} // namespace esphome::ratgdo::secplus2

#endif // PROTOCOL_SECPLUSV2
