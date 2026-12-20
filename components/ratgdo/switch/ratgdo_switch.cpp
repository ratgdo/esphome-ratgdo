#include "ratgdo_switch.h"
#include "../common.h"
#include "../ratgdo_state.h"
#include "esphome/core/log.h"

namespace esphome::ratgdo {

ESPHOME_LOG_TAG(TAG, "ratgdo.switch");

void RATGDOSwitch::dump_config()
{
    LOG_SWITCH("", "RATGDO Switch", this);
    switch (this->switch_type_) {
    case SwitchType::RATGDO_LED:
        ESP_LOGCONFIG(TAG, "  Type: LED");
        break;
    case SwitchType::RATGDO_REVERSE_ENCODER:
        ESP_LOGCONFIG(TAG, "  Type: Reverse Encoder");
        break;
    case SwitchType::RATGDO_TTC_ANSWER:
        ESP_LOGCONFIG(TAG, "  Type: Answer Auto Close Check");
        break;
    default:
        break;
    }
}

void RATGDOSwitch::setup()
{
    switch (this->switch_type_) {
    case SwitchType::RATGDO_LED:
        this->pin_->setup();
#ifdef RATGDO_USE_VEHICLE_SENSORS
        this->parent_->subscribe_vehicle_arriving_state([this](VehicleArrivingState state) {
            this->write_state(state == VehicleArrivingState::YES);
        });
#endif
        break;
#ifdef RATGDO_USE_ENCODER
    case SwitchType::RATGDO_REVERSE_ENCODER:
        this->pref_ = global_preferences->make_preference<bool>(fnv1_hash("ratgdo_reverse_encoder"));
        {
            bool stored = false;
            if (!this->pref_.load(&stored)) {
                ESP_LOGW(TAG, "Failed to load reverse_encoder preference. Defaulting to false.");
            }
            this->parent_->set_reverse_encoder(stored);
            this->publish_state(stored);
        }
        break;
#endif
#ifdef PROTOCOL_SECPLUSV2
    case SwitchType::RATGDO_TTC_ANSWER:
        // Off unless turned on and saved
        this->pref_ = global_preferences->make_preference<bool>(fnv1_hash("ratgdo_ttc_answer"));
        {
            bool stored = false;
            this->pref_.load(&stored);
            this->parent_->set_ttc_answer(stored);
            this->publish_state(stored);
        }
        break;
#endif
    default:
        break;
    }
}

void RATGDOSwitch::write_state(bool state)
{
    switch (this->switch_type_) {
    case SwitchType::RATGDO_LED:
        this->pin_->digital_write(state);
        this->publish_state(state);
        break;
#ifdef RATGDO_USE_ENCODER
    case SwitchType::RATGDO_REVERSE_ENCODER:
        if (!this->pref_.save(&state)) {
            ESP_LOGW(TAG, "Failed to save reverse_encoder preference.");
            return;
        }
        this->parent_->set_reverse_encoder(state);
        this->parent_->recalculate_encoder_state();
        this->publish_state(state);
        break;
#endif
#ifdef PROTOCOL_SECPLUSV2
    case SwitchType::RATGDO_TTC_ANSWER:
        if (!this->pref_.save(&state)) {
            ESP_LOGW(TAG, "Failed to save ttc_answer preference.");
            return;
        }
        this->parent_->set_ttc_answer(state);
        this->publish_state(state);
        break;
#endif
    default:
        break;
    }
}

} // namespace esphome::ratgdo
