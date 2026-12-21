#include "ratgdo_output.h"
#include "../common.h"
#include "../ratgdo_state.h"
#include "esphome/core/log.h"

namespace esphome::ratgdo {

ESPHOME_LOG_TAG(TAG, "ratgdo.output");

// rtttl calls finished_playback() from inside its own stop handling, so a
// song started there is cut off at once; replay after a short gap instead.
static constexpr uint32_t TIMEOUT_REPEAT = 0;
static constexpr uint32_t REPEAT_GAP_MS = 500;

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
        this->cancel_timeout(TIMEOUT_REPEAT);
        this->play();
        this->repeat_ = true;
    } else if (state == DoorActionDelayed::NO) {
        this->repeat_ = false;
        this->cancel_timeout(TIMEOUT_REPEAT);
        // stop() fires on_finished_playback; with repeat_ cleared, finished_playback() does not replay
        if (this->beeper_->is_playing()) {
            this->beeper_->stop();
        }
    }
}

void RATGDOOutput::play()
{
    this->beeper_->play(this->rtttlSong_);
}

void RATGDOOutput::finished_playback()
{
    if (this->repeat_) {
        this->set_timeout(TIMEOUT_REPEAT, REPEAT_GAP_MS, [this]() {
            // The hub defers our door_action_delayed notification, so check its own state:
            // the delay may have ended earlier in this scheduler pass
            if (*this->parent_->door_action_delayed == DoorActionDelayed::YES) {
                this->play();
            }
        });
    }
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
