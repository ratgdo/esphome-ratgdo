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

// The generated functions that get the values below (ObservingPublisher in __init__.py)
void publish_openings(uint16_t value);
void publish_paired_total(uint8_t value);
void publish_paired_remotes(uint8_t value);
void publish_paired_keypads(uint8_t value);
void publish_paired_wall_controls(uint8_t value);
void publish_paired_accessories(uint8_t value);
void publish_light_button_state(ButtonState state);
void publish_close_refused(CloseRefusedState state);
void publish_learn_state(LearnState state);
void publish_ttc_state(TtcState state);
void publish_battery_state(BatteryState state);
void publish_ttc_limit(uint16_t value);
void publish_ttc_countdown(uint16_t value);

class HubSecplus2 {
 public:
  SingleObservable<uint16_t, RATGDO_OPENINGS_OBSERVED, publish_openings> openings{
      0};  // number of times the door has been opened
  SingleObservable<uint8_t, RATGDO_PAIRED_TOTAL_OBSERVED, publish_paired_total> paired_total{PAIRED_DEVICES_UNKNOWN};
  SingleObservable<uint8_t, RATGDO_PAIRED_REMOTES_OBSERVED, publish_paired_remotes> paired_remotes{
      PAIRED_DEVICES_UNKNOWN};
  SingleObservable<uint8_t, RATGDO_PAIRED_KEYPADS_OBSERVED, publish_paired_keypads> paired_keypads{
      PAIRED_DEVICES_UNKNOWN};
  SingleObservable<uint8_t, RATGDO_PAIRED_WALL_CONTROLS_OBSERVED, publish_paired_wall_controls> paired_wall_controls{
      PAIRED_DEVICES_UNKNOWN};
  SingleObservable<uint8_t, RATGDO_PAIRED_ACCESSORIES_OBSERVED, publish_paired_accessories> paired_accessories{
      PAIRED_DEVICES_UNKNOWN};
  SingleObservable<ButtonState, RATGDO_LIGHT_BUTTON_STATE_OBSERVED, publish_light_button_state> light_button_state{
      ButtonState::UNKNOWN};
  SingleObservable<CloseRefusedState, RATGDO_CLOSE_REFUSED_OBSERVED, publish_close_refused> close_refused{
      CloseRefusedState::NO};
  SingleObservable<LearnState, RATGDO_LEARN_STATE_OBSERVED, publish_learn_state> learn_state{LearnState::UNKNOWN};
  SingleObservable<TtcState, RATGDO_TTC_STATE_OBSERVED, publish_ttc_state> ttc_state{TtcState::TTC_UNKNOWN};
  SingleObservable<BatteryState, RATGDO_BATTERY_STATE_OBSERVED, publish_battery_state> battery_state{
      BatteryState::UNKNOWN};
  // Seconds, as the opener reports them; TTC_SECONDS_UNKNOWN until then (and the countdown unless counting)
  SingleObservable<uint16_t, RATGDO_TTC_LIMIT_OBSERVED, publish_ttc_limit> ttc_limit{TTC_SECONDS_UNKNOWN};
  SingleObservable<uint16_t, RATGDO_TTC_COUNTDOWN_OBSERVED, publish_ttc_countdown> ttc_countdown{TTC_SECONDS_UNKNOWN};

  // Whether it changed
  bool received(LearnState learn_state);
  void received(Openings openings);
  void received(PairedDeviceCount pdc);
  void received(TtcState state);
  void received(TtcLimit limit);
  void received(TtcCountdown countdown);
  void received(BatteryState battery_state);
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
