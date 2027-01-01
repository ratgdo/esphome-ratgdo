#include "firmware.h"

namespace {
// Reaches the switch's preference
struct ReverseSwitch : esphome::ratgdo::RATGDOReverseEncoderSwitch {
  static constexpr auto PREF = &ReverseSwitch::pref_;
};
}  // namespace

extern "C" {

int cover_operation() { return static_cast<int>(cover_door->current_operation); }
void cover_stop() { cover_door->make_call().set_command_stop().perform(); }
void cover_toggle() { cover_door->make_call().set_command_toggle().perform(); }
// An empty preference refuses every save, as one does that got no room in the flash
void reverse_saves_fail() { reverse->*ReverseSwitch::PREF = {}; }
}
