#pragma once

#include "../ratgdo.h"
#include "../ratgdo_state.h"
#include "esphome/components/rtttl/rtttl.h"
#include "esphome/core/component.h"

namespace esphome::ratgdo {

enum OutputType {
    RATGDO_BEEPER
};

class RATGDOOutput : public RATGDOClient, public Component {
public:
    void setup() override;
    // The beeper's items in the hub's vehicle_arriving and door_action_delayed functions
#ifdef RATGDO_USE_VEHICLE_SENSORS
    void on_vehicle_arriving(VehicleArrivingState state);
#endif
    void on_door_action_delayed(DoorActionDelayed state);
    void play();
    void finished_playback();
    void dump_config() override;
    void set_output_type(OutputType output_type);
    void set_song(std::string rtttlSong) { this->rtttlSong_ = rtttlSong; }
    void set_rtttl(rtttl::Rtttl* output) { this->beeper_ = output; }
    void set_beep_on_arrival(bool enabled) { this->beep_on_arrival_ = enabled; }

protected:
    OutputType output_type_;
    rtttl::Rtttl* beeper_;
    std::string rtttlSong_;
    bool repeat_ { false };
    bool beep_on_arrival_ { true };
};

} // namespace esphome::ratgdo
