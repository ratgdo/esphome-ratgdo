#pragma once

#include "esphome/core/defines.h"
#include "esphome/core/helpers.h"
#include "observable.h"
#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::ratgdo {

// The hub's values that only Security+ 2.0 reports, a base of RATGDOComponent. Empty for the other protocols, whose
// entities for them are refused (type_requirements() in __init__.py)
#ifdef PROTOCOL_SECPLUSV2

class HubSecplus2 {
 public:
  SingleObservable<uint16_t, RATGDO_OPENINGS_OBSERVED> openings{0};  // number of times the door has been opened
  SingleObservable<uint8_t, RATGDO_PAIRED_TOTAL_OBSERVED> paired_total{PAIRED_DEVICES_UNKNOWN};
  SingleObservable<uint8_t, RATGDO_PAIRED_REMOTES_OBSERVED> paired_remotes{PAIRED_DEVICES_UNKNOWN};
  SingleObservable<uint8_t, RATGDO_PAIRED_KEYPADS_OBSERVED> paired_keypads{PAIRED_DEVICES_UNKNOWN};
  SingleObservable<uint8_t, RATGDO_PAIRED_WALL_CONTROLS_OBSERVED> paired_wall_controls{PAIRED_DEVICES_UNKNOWN};
  SingleObservable<uint8_t, RATGDO_PAIRED_ACCESSORIES_OBSERVED> paired_accessories{PAIRED_DEVICES_UNKNOWN};
  SingleObservable<ButtonState, RATGDO_LIGHT_BUTTON_STATE_OBSERVED> light_button_state{ButtonState::UNKNOWN};
  SingleObservable<CloseRefusedState, RATGDO_CLOSE_REFUSED_OBSERVED> close_refused{CloseRefusedState::NO};
  SingleObservable<LearnState, RATGDO_LEARN_STATE_OBSERVED> learn_state{LearnState::UNKNOWN};
  SingleObservable<TtcState, RATGDO_TTC_STATE_OBSERVED> ttc_state{TtcState::TTC_UNKNOWN};
  SingleObservable<BatteryState, RATGDO_BATTERY_STATE_OBSERVED> battery_state{BatteryState::UNKNOWN};
  // Seconds, as the opener reports them; TTC_SECONDS_UNKNOWN until then (and the countdown unless counting)
  SingleObservable<uint16_t, RATGDO_TTC_LIMIT_OBSERVED> ttc_limit{TTC_SECONDS_UNKNOWN};
  SingleObservable<uint16_t, RATGDO_TTC_COUNTDOWN_OBSERVED> ttc_countdown{TTC_SECONDS_UNKNOWN};

  // Whether it changed
  bool received(LearnState learn_state);
  void received(Openings openings);
  void received(PairedDeviceCount pdc);
  void received(TtcState state);
  void received(TtcLimit limit);
  void received(TtcCountdown countdown);
  void received(BatteryState battery_state);

  void set_close_refused_publisher(void (*fn)(CloseRefusedState)) { this->close_refused.subscribe(fn); }
  void set_light_button_state_publisher(void (*fn)(ButtonState)) { this->light_button_state.subscribe(fn); }
  void set_openings_publisher(void (*fn)(uint16_t)) { this->openings.subscribe(fn); }
  void set_paired_total_publisher(void (*fn)(uint8_t)) { this->paired_total.subscribe(fn); }
  void set_paired_remotes_publisher(void (*fn)(uint8_t)) { this->paired_remotes.subscribe(fn); }
  void set_paired_keypads_publisher(void (*fn)(uint8_t)) { this->paired_keypads.subscribe(fn); }
  void set_paired_wall_controls_publisher(void (*fn)(uint8_t)) { this->paired_wall_controls.subscribe(fn); }
  void set_paired_accessories_publisher(void (*fn)(uint8_t)) { this->paired_accessories.subscribe(fn); }
  void set_battery_state_publisher(void (*fn)(BatteryState)) { this->battery_state.subscribe(fn); }
  void set_ttc_state_publisher(void (*fn)(TtcState)) { this->ttc_state.subscribe(fn); }
  void set_ttc_limit_publisher(void (*fn)(uint16_t)) { this->ttc_limit.subscribe(fn); }
  void set_ttc_countdown_publisher(void (*fn)(uint16_t)) { this->ttc_countdown.subscribe(fn); }
  void set_learn_state_publisher(void (*fn)(LearnState)) { this->learn_state.subscribe(fn); }
};

// Calls f(kind, count) for each kind of paired device, with the hub's value that holds its count.
// Inlined into its caller, to save flash
template<typename Hub, typename F> inline void ESPHOME_ALWAYS_INLINE for_each_paired_count(Hub &hub, F f) {
  f(PairedDevice::ALL, hub.paired_total);
  f(PairedDevice::REMOTE, hub.paired_remotes);
  f(PairedDevice::KEYPAD, hub.paired_keypads);
  f(PairedDevice::WALL_CONTROL, hub.paired_wall_controls);
  f(PairedDevice::ACCESSORY, hub.paired_accessories);
}

#else

class HubSecplus2 {};

#endif

}  // namespace esphome::ratgdo
