#pragma once

#include "esphome/core/helpers.h"
#include "ratgdo_state.h"

namespace esphome::ratgdo {

// Calls f(kind, count) for each kind of paired device, with the hub's value that holds its count.
// Inlined into its caller, to save flash
template<typename Hub, typename F> inline void ESPHOME_ALWAYS_INLINE for_each_paired_count(Hub &hub, F f) {
  f(PairedDevice::ALL, hub.paired_total);
  f(PairedDevice::REMOTE, hub.paired_remotes);
  f(PairedDevice::KEYPAD, hub.paired_keypads);
  f(PairedDevice::WALL_CONTROL, hub.paired_wall_controls);
  f(PairedDevice::ACCESSORY, hub.paired_accessories);
}

// Stores a reported count in the hub's value for its kind; an unknown kind is ignored.
// Inlined into its caller, to save flash
template<typename Hub> inline void ESPHOME_ALWAYS_INLINE store_paired_count(Hub &hub, PairedDeviceCount pdc) {
  for_each_paired_count(hub, [&pdc](PairedDevice kind, auto &count) {
    if (kind == pdc.kind) {
      count = pdc.count;
    }
  });
}

}  // namespace esphome::ratgdo
