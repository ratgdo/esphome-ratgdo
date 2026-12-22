#include "ratgdo_encoder_sensor.h"

#ifdef RATGDO_USE_ENCODER
#include "esphome/core/log.h"

namespace esphome::ratgdo {

ESPHOME_LOG_TAG(TAG, "ratgdo.sensor");

void RATGDOEncoderSensor::setup()
{
    this->parent_->setup_encoder_sensor(this);
}

void RATGDOEncoderSensor::dump_config()
{
    LOG_SENSOR("", "RATGDO Encoder", this);
}

} // namespace esphome::ratgdo

#endif
