#include "ratgdo_number.h"
#include "../common.h"
#include "../ratgdo_state.h"
#include "esphome/core/log.h"

namespace esphome::ratgdo {

using protocol::SetClientID;
using protocol::SetRollingCodeCounter;

float normalize_client_id(float client_id)
{
    uint32_t int_value = static_cast<uint32_t>(client_id);
    if ((int_value & 0xFFF) != 0x539) {
        client_id = ceil((client_id - 0x539) / 0x1000) * 0x1000 + 0x539;
    }
    return client_id;
}

ESPHOME_LOG_TAG(TAG, "ratgdo.number");

void RATGDONumber::dump_config()
{
    LOG_NUMBER("", "RATGDO Number", this);
    switch (this->number_type_) {
    case RATGDO_CLIENT_ID:
        ESP_LOGCONFIG(TAG, " Type: Client ID");
        break;
    case RATGDO_ROLLING_CODE_COUNTER:
        ESP_LOGCONFIG(TAG, "  Type: Rolling Code Counter");
        break;
    case RATGDO_OPENING_DURATION:
        ESP_LOGCONFIG(TAG, "  Type: Opening Duration");
        break;
    case RATGDO_CLOSING_DURATION:
        ESP_LOGCONFIG(TAG, "  Type: Closing Duration");
        break;
#ifdef RATGDO_USE_CLOSING_DELAY
    case RATGDO_CLOSING_DELAY:
        ESP_LOGCONFIG(TAG, "  Type: Closing Delay");
        break;
#endif
#ifdef RATGDO_USE_DISTANCE_SENSOR
    case RATGDO_TARGET_DISTANCE_MEASUREMENT:
        ESP_LOGCONFIG(TAG, " Type: Target Distance Measurement");
        break;
#endif
    default:
        break;
    }
}

void RATGDONumber::setup()
{
    float value;
    this->pref_ = this->make_entity_preference<float>();
    if (!this->pref_.load(&value)) {
        if (this->number_type_ == RATGDO_CLIENT_ID) {
            value = ((random_uint32() + 1) % 0x7FF) << 12 | 0x539; // max size limited to be precisely convertible to float
        } else {
            value = 0;
        }
    } else {
        if (this->number_type_ == RATGDO_CLIENT_ID) {
            uint32_t int_value = static_cast<uint32_t>(value);
            if ((int_value & 0xFFF) != 0x539) {
                value = ((random_uint32() + 1) % 0x7FF) << 12 | 0x539; // max size limited to be precisely convertible to float
                this->pref_.save(&value);
            }
        }
    }
    this->control(value);

    switch (this->number_type_) {
    case RATGDO_ROLLING_CODE_COUNTER:
        this->parent_->subscribe_rolling_code_counter([this](uint32_t value) {
            this->update_state(value);
        });
        break;
    case RATGDO_OPENING_DURATION:
        this->parent_->subscribe_opening_duration([this](float value) {
            this->update_state(value);
        });
        break;
    case RATGDO_CLOSING_DURATION:
        this->parent_->subscribe_closing_duration([this](float value) {
            this->update_state(value);
        });
        break;
#ifdef RATGDO_USE_CLOSING_DELAY
    case RATGDO_CLOSING_DELAY:
        this->parent_->subscribe_closing_delay([this](uint32_t value) {
            this->update_state(value);
        });
        break;
#endif
#ifdef RATGDO_USE_DISTANCE_SENSOR
    case RATGDO_TARGET_DISTANCE_MEASUREMENT:
        // this->parent_->subscribe_target_distance_measurement([=](float value) {
        //     this->update_state(value);
        // });
        break;
#endif
    default:
        break;
    }
}

void RATGDONumber::update_state(float value)
{
    if (value == this->state) {
        return;
    }
    this->pref_.save(&value);
    this->publish_state(value);
}

void RATGDONumber::control(float value)
{
    switch (this->number_type_) {
    case RATGDO_ROLLING_CODE_COUNTER:
        this->parent_->call_protocol(SetRollingCodeCounter { static_cast<uint32_t>(value) });
        break;
    case RATGDO_OPENING_DURATION:
        this->parent_->set_opening_duration(value);
        break;
    case RATGDO_CLOSING_DURATION:
        this->parent_->set_closing_duration(value);
        break;
#ifdef RATGDO_USE_CLOSING_DELAY
    case RATGDO_CLOSING_DELAY:
        this->parent_->set_closing_delay(value);
        break;
#endif
    case RATGDO_CLIENT_ID:
        value = normalize_client_id(value);
        this->parent_->call_protocol(SetClientID { static_cast<uint32_t>(value) });
        break;
#ifdef RATGDO_USE_DISTANCE_SENSOR
    case RATGDO_TARGET_DISTANCE_MEASUREMENT:
        this->parent_->set_target_distance_measurement(value);
        break;
#endif
    default:
        break;
    }
    this->update_state(value);
}

} // namespace esphome::ratgdo
