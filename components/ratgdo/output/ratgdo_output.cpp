#include "ratgdo_output.h"
#include "../common.h"
#include "../ratgdo_state.h"
#include "esphome/core/log.h"

namespace esphome::ratgdo {

ESPHOME_LOG_TAG(TAG, "ratgdo.output");

void RATGDOOutput::setup()
{
    ESP_LOGD(TAG, "Output was setup");
}

#ifdef RATGDO_USE_VEHICLE_SENSORS
void RATGDOOutput::on_vehicle_arriving(VehicleArrivingState state)
{
    if (state == VehicleArrivingState::YES && this->beep_on_arrival_) {
        this->play();
    }
}
#endif

void RATGDOOutput::on_door_action_delayed(DoorActionDelayed state)
{
    if (state == DoorActionDelayed::YES) {
        this->repeat_ = true;
        this->play();
    } else if (state == DoorActionDelayed::NO) {
        this->repeat_ = false;
    }
}

void RATGDOOutput::play()
{
    this->beeper_->play(this->rtttlSong_);
}

void RATGDOOutput::finished_playback()
{
    if (this->repeat_)
        this->play();
}

void RATGDOOutput::dump_config()
{
    if (this->output_type_ == OutputType::RATGDO_BEEPER) {
        ESP_LOGCONFIG(TAG, "  Type: Beeper");
    }
}

void RATGDOOutput::set_output_type(OutputType output_type_)
{
    this->output_type_ = output_type_;
}

} // namespace esphome::ratgdo
