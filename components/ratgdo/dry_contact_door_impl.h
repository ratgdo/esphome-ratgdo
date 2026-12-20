#pragma once

// Definitions for DryContactDoor (dry_contact_door.h). dry_contact.cpp defines
// RATGDO_DRY_CONTACT_DOOR_IMPL and includes this once; the guard keeps it out of the main.cpp
// ESPHome generates, which includes every header in the component. The including file supplies TAG
// and the ESP_LOG macros. Host supplies limits_, door_state_, ratgdo_ (door_state, received(),
// set_timeout()), tx_pin_, discrete_open_pin_ and discrete_close_pin_ (digital_write()).

#ifdef RATGDO_DRY_CONTACT_DOOR_IMPL

#include "dry_contact_door.h"

namespace esphome::ratgdo::dry_contact {

template <typename Host>
void DryContactDoor<Host>::set_open_limit(bool state)
{
    ESP_LOGD(TAG, "Set open_limit_reached to %d", state);
    this->host_()->limits_.last_open_limit = this->host_()->limits_.open_limit_reached;
    this->host_()->limits_.last_close_limit = false;
    this->host_()->limits_.open_limit_reached = state;
    this->send_door_state();
}

template <typename Host>
void DryContactDoor<Host>::set_close_limit(bool state)
{
    ESP_LOGD(TAG, "Set close_limit_reached to %d", state);
    this->host_()->limits_.last_close_limit = this->host_()->limits_.close_limit_reached;
    this->host_()->limits_.last_open_limit = false;
    this->host_()->limits_.close_limit_reached = state;
    this->send_door_state();
}

template <typename Host>
void DryContactDoor<Host>::send_door_state()
{
    if (this->host_()->limits_.open_limit_reached) {
        this->host_()->door_state_ = DoorState::OPEN;
    } else if (this->host_()->limits_.close_limit_reached) {
        this->host_()->door_state_ = DoorState::CLOSED;
    } else if (this->host_()->limits_.last_close_limit) {
        this->host_()->door_state_ = DoorState::OPENING;
    } else if (this->host_()->limits_.last_open_limit) {
        this->host_()->door_state_ = DoorState::CLOSING;
    } else if (this->host_()->door_state_ != DoorState::UNKNOWN) {
        // Neither limit is reached and neither just changed (a sync rereads them): nothing new,
        // and the door may have stopped since the move this cached
        return;
    }

    this->parent_()->received(this->host_()->door_state_);
}

template <typename Host>
void DryContactDoor<Host>::on_obstruction_state(ObstructionState state)
{
    if (state == ObstructionState::OBSTRUCTED && *this->parent_()->door_state == DoorState::CLOSING) {
        this->parent_()->opener_reversed();
#ifndef RATGDO_USE_ENCODER
        // The limit switches only report the ends of travel: the reversal is reported here. An
        // encoder counts it
        this->host_()->door_state_ = DoorState::OPENING;
        this->parent_()->received(this->host_()->door_state_);
#endif
    }
}

template <typename Host>
void DryContactDoor<Host>::door_action(DoorAction action)
{
    // Encoder builds do not have physical limit switches
    // so `limits_` is never updated. Instead, we rely on the derived `door_state`
    // which correctly reflects the software-calibrated limits.
#ifdef RATGDO_USE_ENCODER
    auto current_state = *this->parent_()->door_state;
    if (action == DoorAction::OPEN && current_state == DoorState::OPEN) {
        ESP_LOGW(TAG, "The door is already fully open. Ignoring door action: %s", LOG_STR_ARG(DoorAction_to_string(action)));
        return;
    }
    if (action == DoorAction::CLOSE && current_state == DoorState::CLOSED) {
        ESP_LOGW(TAG, "The door is already fully closed. Ignoring door action: %s", LOG_STR_ARG(DoorAction_to_string(action)));
        return;
    }
#else
    if (action == DoorAction::OPEN && this->host_()->limits_.open_limit_reached) {
        ESP_LOGW(TAG, "The door is already fully open. Ignoring door action: %s", LOG_STR_ARG(DoorAction_to_string(action)));
        return;
    }
    if (action == DoorAction::CLOSE && this->host_()->limits_.close_limit_reached) {
        ESP_LOGW(TAG, "The door is already fully closed. Ignoring door action: %s", LOG_STR_ARG(DoorAction_to_string(action)));
        return;
    }
#endif

    ESP_LOG1(TAG, "Door action: %s", LOG_STR_ARG(DoorAction_to_string(action)));

    if (action == DoorAction::OPEN && this->host_()->discrete_open_pin_ != nullptr) {
        this->host_()->discrete_open_pin_->digital_write(1);
        this->parent_()->set_timeout(500, [this] {
            this->host_()->discrete_open_pin_->digital_write(0);
        });
    }

    if (action == DoorAction::CLOSE && this->host_()->discrete_close_pin_ != nullptr) {
        this->host_()->discrete_close_pin_->digital_write(1);
        this->parent_()->set_timeout(500, [this] {
            this->host_()->discrete_close_pin_->digital_write(0);
        });
    }

    this->host_()->tx_pin_->digital_write(1); // Single button control
    this->parent_()->set_timeout(500, [this] {
        this->host_()->tx_pin_->digital_write(0);
    });
}

} // namespace esphome::ratgdo::dry_contact

#endif // RATGDO_DRY_CONTACT_DOOR_IMPL
