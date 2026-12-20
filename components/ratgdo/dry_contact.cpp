
#ifdef PROTOCOL_DRYCONTACT

#include "dry_contact.h"
#include "common.h"
#include "esphome/core/gpio.h"
#include "esphome/core/log.h"
#include "esphome/core/scheduler.h"
#include "ratgdo.h"

namespace esphome::ratgdo::dry_contact {

ESPHOME_LOG_TAG(TAG, "ratgdo_dry_contact");

void DryContact::setup(RATGDOComponent* ratgdo, Scheduler* scheduler, InternalGPIOPin* rx_pin, InternalGPIOPin* tx_pin)
{
    this->ratgdo_ = ratgdo;
    this->scheduler_ = scheduler;
    this->tx_pin_ = tx_pin;
    this->rx_pin_ = rx_pin;

    this->limits_.open_limit_reached = 0;
    this->limits_.last_open_limit = 0;
    this->limits_.close_limit_reached = 0;
    this->limits_.last_close_limit = 0;
    this->door_state_ = DoorState::UNKNOWN;
#ifndef RATGDO_USE_ENCODER
    // An encoder counts the reversal itself
    ratgdo->obstruction_state.subscribe([this](ObstructionState state) { this->on_obstruction_state(state); });
#endif
}

void DryContact::loop()
{
}

void DryContact::dump_config()
{
    ESP_LOGCONFIG(TAG, "  Protocol: dry contact");
}

void DryContact::sync()
{
    ESP_LOG1(TAG, "Ignoring sync action");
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

Result DryContact::call(Args args)
{
    return { };
}

} // namespace esphome::ratgdo::dry_contact

// DryContact's limit switch and door action handling (dry_contact_door.h); it uses TAG above
#define RATGDO_DRY_CONTACT_DOOR_IMPL
#include "dry_contact_door_impl.h"

namespace esphome::ratgdo::dry_contact {
template class DryContactDoor<DryContact>;
} // namespace esphome::ratgdo::dry_contact

#endif // PROTOCOL_DRYCONTACT
