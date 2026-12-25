#pragma once

#include "esphome/core/helpers.h"
#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::ratgdo {

// Calls f(kind, count) for each kind of paired device, with the hub's value that holds its count.
// Inlined: a copy for each type of value takes more flash
template<typename Hub, typename F> inline void ESPHOME_ALWAYS_INLINE for_each_paired_count(Hub &hub, F f) {
  f(PairedDevice::ALL, hub.paired_total);
  f(PairedDevice::REMOTE, hub.paired_remotes);
  f(PairedDevice::KEYPAD, hub.paired_keypads);
  f(PairedDevice::WALL_CONTROL, hub.paired_wall_controls);
  f(PairedDevice::ACCESSORY, hub.paired_accessories);
}

// Calls f with each kind from first to the one named, or to the last kind for ALL
template<typename F> void for_paired_kinds(PairedDevice first, PairedDevice named, F f) {
  const PairedDevice last = named == PairedDevice::ALL ? PairedDevice::ACCESSORY : named;
  for (unsigned kind = static_cast<unsigned>(first); kind <= static_cast<unsigned>(last); kind++) {
    f(static_cast<PairedDevice>(kind));
  }
}

}  // namespace esphome::ratgdo
