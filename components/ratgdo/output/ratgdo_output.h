#pragma once

#include "../ratgdo.h"
#include "../ratgdo_state.h"
#include "esphome/components/rtttl/rtttl.h"
#include "esphome/core/component.h"

namespace esphome::ratgdo {

class RATGDOOutput : public RATGDOClient, public Component {
 public:
  void setup() override;
  // The beeper's items in the hub's vehicle_arriving and door_action_delayed functions
#ifdef RATGDO_USE_VEHICLE_SENSORS
  void on_vehicle_arriving(VehicleArrivingState state);
#endif
  void on_door_action_delayed(DoorActionDelayed state);
  void play();
  // Public for older YAML that calls it from rtttl's on_finished_playback; a second call only restarts the gap
  void finished_playback();
  void dump_config() override;
  void set_song(rtttl::StaticSong song) { this->song_ = song; }
  void set_rtttl(rtttl::Rtttl *output) { this->beeper_ = output; }
  void set_beep_on_arrival(bool enabled) { this->beep_on_arrival_ = enabled; }

 protected:
  rtttl::Rtttl *beeper_;
  rtttl::StaticSong song_;
  bool repeat_{false};
  bool beep_on_arrival_{true};
};

}  // namespace esphome::ratgdo
