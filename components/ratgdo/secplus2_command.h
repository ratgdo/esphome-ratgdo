#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::ratgdo::secplus2 {

// clang-format off: one value per line
ENUM_SPARSE(CommandType, uint16_t,
  (UNKNOWN, 0x000),
  (GET_STATUS, 0x080),
  (STATUS, 0x081),
  (OBST_1, 0x084),  // sent as the beam breaks and as it clears, see beam_received_()
  (OBST_2, 0x085),  // follows an OBST_1; byte2 has CLOSE_REFUSED
  (GET_BATTERY, 0x09c),  // answered by a BATTERY_STATUS
  (BATTERY_STATUS, 0x09d),  // byte1 is a BatteryState; also broadcast when it changes
  (TTC_GET_STATE, 0x0a0),
  (TTC_STATE, 0x0a1),  // byte1 is a TtcState

  (LEARN, 0x181),
  (LOCK, 0x18c),
  (DOOR_ACTION, 0x280),
  (LIGHT, 0x281),
  (MOTOR_ON, 0x284),
  (MOTION, 0x285),

  (GET_PAIRED_DEVICES, 0x307),  // nibble 0 for total, 1 wireless, 2 keypads, 3 wall, 4 accessories.
  (PAIRED_DEVICES, 0x308),  // byte2 holds number of paired devices
  (CLEAR_PAIRED_DEVICES, 0x30D),  // nibble 0 to clear remotes, 1 keypads, 2 wall, 3 accessories (offset from above)

  (LEARN_1, 0x391),
  (PING, 0x392),
  (PING_RESP, 0x393),

  (TTC_GET_LIMIT, 0x400),  // answered by TTC_LIMIT
  (TTC_LIMIT, 0x401),  // the auto close limit: seconds = (byte1<<8)+byte2
  (TTC_SET_LIMIT, 0x402),  // sets the limit: seconds = (byte1<<8)+byte2
  (TTC_ACTION, 0x408),  // byte1 4 toggles hold, 5 disables TTC
  (TTC_GET_COUNTDOWN, 0x409),  // answered by a TTC_COUNTDOWN
  (TTC_COUNTDOWN, 0x40a),  // seconds left = (byte1<<8)+byte2; broadcast about every 60 s while counting
  (GET_OPENINGS, 0x48b),
  (OPENINGS, 0x48c),  // openings = (byte1<<8)+byte2
)
// clang-format on

// Four bytes, as on the wire: a 12-bit command type and a 4-bit nibble, then byte1 and byte2
struct Command {
  uint8_t byte1{0};
  uint8_t byte2{0};

  Command() = default;
  Command(CommandType type, uint8_t nibble = 0, uint8_t byte1 = 0, uint8_t byte2 = 0)
      : byte1(byte1), byte2(byte2), type_nibble_(pack(type, nibble)) {}
  CommandType type() const { return static_cast<CommandType>(this->type_nibble_ & TYPE_MASK); }
  uint8_t nibble() const { return this->type_nibble_ >> NIBBLE_SHIFT; }
  // Only of a DOOR_ACTION
  DoorAction door_action() const { return static_cast<DoorAction>(this->nibble()); }
  // A door button press, not its release
  bool is_door_press() const;
  // For two queries: they say all they ask in the type and the nibble, their other bytes are 0
  bool same_query(const Command &other) const { return this->type_nibble_ == other.type_nibble_; }

 private:
  static constexpr uint16_t TYPE_MASK = 0x0fff;
  static constexpr uint8_t NIBBLE_SHIFT = 12;
  static uint16_t pack(CommandType type, uint8_t nibble) {
    return (static_cast<uint16_t>(type) & TYPE_MASK) | static_cast<uint16_t>((nibble & 0xf) << NIBBLE_SHIFT);
  }
  uint16_t type_nibble_{static_cast<uint16_t>(CommandType::UNKNOWN)};
};
static_assert(sizeof(Command) == 4, "a command is the 4 bytes it is on the wire");

// From something that may switch the light, or flash it: the door, a button, motion, the beam (the opener turns its
// light on as it breaks), the warning before an auto close. Not an answer to one of ratgdo's queries
inline bool may_switch_light(const Command &cmd) {
  static_assert((static_cast<uint16_t>(CommandType::DOOR_ACTION) >> 4) == 0x28 &&
                (static_cast<uint16_t>(CommandType::LIGHT) >> 4) == 0x28 &&
                (static_cast<uint16_t>(CommandType::MOTOR_ON) >> 4) == 0x28 &&
                (static_cast<uint16_t>(CommandType::MOTION) >> 4) == 0x28);
  return (static_cast<uint16_t>(cmd.type()) >> 4) == 0x28 || cmd.type() == CommandType::OBST_1 ||
         (cmd.type() == CommandType::TTC_STATE && cmd.byte1 == static_cast<uint8_t>(TtcState::TTC_CLOSING_ALERT));
}

// A door command is a button press then its release: byte1 says which. Byte2 is 1 in both for a command that
// acts at once. With 0 in both, the opener sounds a warning and flashes its light before it closes the door (a CLOSE
// only; not tried with the others)
static constexpr uint8_t DOOR_BUTTON_PRESSED = 1;
static constexpr uint8_t DOOR_BUTTON_RELEASED = 0;
static constexpr uint8_t DOOR_AT_ONCE = 1;
static constexpr uint8_t DOOR_AFTER_WARNING = 0;
inline Command door_press(DoorAction action, bool warns = false) {
  return Command(CommandType::DOOR_ACTION, static_cast<uint8_t>(action), DOOR_BUTTON_PRESSED,
                 warns ? DOOR_AFTER_WARNING : DOOR_AT_ONCE);
}
inline Command door_release(uint8_t action_nibble, bool warns) {
  return Command(CommandType::DOOR_ACTION, action_nibble, DOOR_BUTTON_RELEASED,
                 warns ? DOOR_AFTER_WARNING : DOOR_AT_ONCE);
}
inline bool Command::is_door_press() const {
  return this->type() == CommandType::DOOR_ACTION && this->byte1 == DOOR_BUTTON_PRESSED;
}

// CLEAR_PAIRED_DEVICES numbers the kinds from 0 for remotes: one below PairedDevice, where 0 is ALL
inline Command clear_paired_command(PairedDevice kind) {
  return Command(CommandType::CLEAR_PAIRED_DEVICES,
                 static_cast<uint8_t>(kind) - static_cast<uint8_t>(PairedDevice::REMOTE));
}

// GET_BATTERY goes out with nibble 5, as the wall control sends it
static constexpr uint8_t BATTERY_NIBBLE = 5;

// TTC commands go out with nibble 1, as the wall control sends them
static constexpr uint8_t TTC_NIBBLE = 1;
// TTC_ACTION byte1: toggle hold (HOLD and REL on an 880LM wall control), or turn auto close off
static constexpr uint8_t TTC_ACTION_TOGGLE_HOLD = 0x04;
static constexpr uint8_t TTC_ACTION_DISABLE = 0x05;
// A wall control's answer to the opener's TTC_GET_STATE (TTC_STATE byte1); not a TtcState
static constexpr uint8_t TTC_WALL_CONTROL_ACK = 0x01;

inline Command ttc_command(CommandType type, uint8_t byte1 = 0, uint8_t byte2 = 0) {
  return Command(type, TTC_NIBBLE, byte1, byte2);
}
// The auto close limit in seconds, high byte first as TTC_LIMIT reports it
inline Command ttc_set_limit_command(uint16_t seconds) {
  return ttc_command(CommandType::TTC_SET_LIMIT, static_cast<uint8_t>(seconds >> 8),
                     static_cast<uint8_t>(seconds & 0xff));
}

// Byte2 of an OBST_2: the opener refused a close because the beam was blocked. It stays set until the
// door has closed, when the opener sends an OBST_2 without it
static constexpr uint8_t CLOSE_REFUSED = 0x20;

// LEARN nibbles, as the wall control's learn button sends them
static constexpr uint8_t LEARN_NIBBLE_IDLE = 0;
static constexpr uint8_t LEARN_NIBBLE_ACTIVATE = 1;

}  // namespace esphome::ratgdo::secplus2

#endif  // PROTOCOL_SECPLUSV2
