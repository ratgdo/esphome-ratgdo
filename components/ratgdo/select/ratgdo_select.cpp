#include "ratgdo_select.h"
#include "../common.h"
#include "esphome/core/log.h"

namespace esphome::ratgdo {

ESPHOME_LOG_TAG(TAG, "ratgdo.select");

void RATGDOSelect::dump_config()
{
    LOG_SELECT("", "RATGDO Select", this);
    switch (this->select_type_) {
    case SelectType::RATGDO_LOG_LEVEL:
        ESP_LOGCONFIG(TAG, "  Type: Log Level");
        break;
    default:
        break;
    }
}

void RATGDOSelect::setup()
{
    switch (this->select_type_) {
    case SelectType::RATGDO_LOG_LEVEL:
        if (this->has_index(log_level)) {
            this->publish_state(static_cast<size_t>(log_level));
        }
        break;
    default:
        break;
    }
}

void RATGDOSelect::control(size_t index)
{
    switch (this->select_type_) {
    case SelectType::RATGDO_LOG_LEVEL:
        if (!this->has_index(index)) {
            return;
        }
        log_level = static_cast<uint8_t>(index);
        ESP_LOGI(TAG, "Log level set to %s", this->option_at(index));
        this->publish_state(index);
        break;
    default:
        break;
    }
}

} // namespace esphome::ratgdo
