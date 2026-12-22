
#ifdef PROTOCOL_DRYCONTACT

#include "dry_contact.h"
#include "common.h"
#include "esphome/core/gpio.h"
#include "esphome/core/log.h"
#include "ratgdo.h"

namespace esphome::ratgdo::dry_contact {

ESPHOME_LOG_TAG(TAG, "ratgdo_dry_contact");

void DryContact::setup(RATGDOComponent* ratgdo, [[maybe_unused]] InternalGPIOPin* rx_pin, InternalGPIOPin* tx_pin)
{
    this->ratgdo_ = ratgdo;
    this->tx_pin_ = tx_pin;
#if RATGDO_BUTTON_STATE_OBSERVED
    this->rx_pin_ = rx_pin;
#endif
}

void DryContact::loop()
{
#if RATGDO_BUTTON_STATE_OBSERVED
    // The receive transistor inverts the control line: high while a button shorts it
    this->set_wall_button(this->rx_pin_->digital_read());
#endif
}

void DryContact::dump_config()
{
    ESP_LOGCONFIG(TAG, "  Protocol: dry contact");
}

void DryContact::sync()
{
    if (this->ratgdo_->encoder_sync()) {
        return; // the count shows the door: no limit switches
    }
    // The switches' first state calls no callback
    if (this->open_sensor_ != nullptr) {
        this->set_open_limit(this->open_sensor_->state);
    }
    if (this->close_sensor_ != nullptr) {
        this->set_close_limit(this->close_sensor_->state);
    }
}

void DryContact::set_open_sensor(RATGDOComponent* ratgdo, binary_sensor::BinarySensor* sensor)
{
    this->ratgdo_ = ratgdo;
    this->open_sensor_ = sensor;
    sensor->add_on_state_callback([this](bool reached) {
        this->set_open_limit(reached);
        this->ratgdo_->door_position = 1.0;
    });
}

void DryContact::set_close_sensor(RATGDOComponent* ratgdo, binary_sensor::BinarySensor* sensor)
{
    this->ratgdo_ = ratgdo;
    this->close_sensor_ = sensor;
    sensor->add_on_state_callback([this](bool reached) {
        this->set_close_limit(reached);
        this->ratgdo_->door_position = 0.0;
    });
}

void DryContact::light_action(LightAction action)
{
    ESP_LOG1(TAG, "Ignoring light action");
    return;
}

void DryContact::lock_action(LockAction action)
{
    ESP_LOG1(TAG, "Ignoring lock action");
    return;
}

} // namespace esphome::ratgdo::dry_contact

// DryContact's limit switch and door action handling (dry_contact_door.h); it uses TAG above
#define RATGDO_DRY_CONTACT_DOOR_IMPL
#include "dry_contact_door_impl.h"

namespace esphome::ratgdo::dry_contact {
template class DryContactDoor<DryContact>;
} // namespace esphome::ratgdo::dry_contact

#endif // PROTOCOL_DRYCONTACT
