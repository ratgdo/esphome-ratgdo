#pragma once

// Definitions for Secplus1Door (secplus1_door.h). secplus1.cpp defines RATGDO_SECPLUS1_DOOR_IMPL and
// includes this once; the guard keeps it out of the main.cpp ESPHome generates, which includes every
// header in the component. The including file supplies what door_control_impl.h lists for
// DoorControl (TAG, scheduler_ids, the ESP_LOG macros, millis()) plus DOOR_STATE_CALLBACK_TIMEOUT.
// Host supplies door_state, maybe_door_state, flags_.door_moving, flags_.is_0x37_panel,
// on_door_state_, enqueue_transmit(), ratgdo_->received(DoorState) and scheduler_->set_timeout() /
// cancel_timeout() taking ratgdo_ as the component, and DOOR_MOVING_TIMEOUT.

#ifdef RATGDO_SECPLUS1_DOOR_IMPL

#include "secplus1_door.h"

namespace esphome::ratgdo::secplus1 {

template <typename Host>
void Secplus1Door<Host>::set_door_state_expiry()
{
    this->host_()->scheduler_->set_timeout(this->host_()->ratgdo_, TIMEOUT_DOOR_STATE_EXPIRY, DOOR_STATE_CALLBACK_TIMEOUT, [this]() {
        ESP_LOGW(TAG, "Door state callback expired, clearing");
        this->host_()->on_door_state_.clear();
    });
}

// door_moving makes ratgdo query the door status after every wall panel poll. The opener reports
// the door at rest, which clears it; behind a 0x37 wall panel it never answers (#723), so the
// flag also expires once any move would be over
template <typename Host>
void Secplus1Door<Host>::set_door_moving(bool moving)
{
    this->host_()->flags_.door_moving = moving;
    if (moving) {
        this->host_()->scheduler_->set_timeout(this->host_()->ratgdo_, TIMEOUT_DOOR_MOVING_EXPIRY, DOOR_MOVING_TIMEOUT, [this]() {
            ESP_LOGD(TAG, "No door status since the move started; polling at the idle rate");
            this->host_()->flags_.door_moving = false;
        });
    } else {
        this->host_()->scheduler_->cancel_timeout(this->host_()->ratgdo_, TIMEOUT_DOOR_MOVING_EXPIRY);
    }
}

template <typename Host>
void Secplus1Door<Host>::cancel_door_state_expiry()
{
    this->host_()->scheduler_->cancel_timeout(this->host_()->ratgdo_, TIMEOUT_DOOR_STATE_EXPIRY);
}

// A new command replaces what the last one still had queued: its next toggle is stale
template <typename Host>
void Secplus1Door<Host>::drop_sequence()
{
    if (this->host_()->on_door_state_.count()) {
        ESP_LOGD(TAG, "Dropping the rest of the previous toggle sequence");
        this->host_()->on_door_state_.clear();
        this->cancel_door_state_expiry();
    }
}

template <typename Host>
void Secplus1Door<Host>::door_action(DoorAction action)
{
    ESP_LOG1(TAG, "Door action: %s, door state: %s", LOG_STR_ARG(DoorAction_to_string(action)), LOG_STR_ARG(DoorState_to_string(this->host_()->door_state)));
    if (action == DoorAction::UNKNOWN) {
        return;
    }
    this->drop_sequence();

    if (action == DoorAction::TOGGLE) {
        this->toggle_door();
    } else if (action == DoorAction::OPEN) {
        if (this->host_()->door_state == DoorState::CLOSED || this->host_()->door_state == DoorState::CLOSING) {
            this->toggle_door();
        } else if (this->host_()->door_state == DoorState::STOPPED) {
            this->toggle_door(); // this starts closing door
            // When the outer callback fires and registers an inner callback,
            // on_door_state() replaces the outer's expiry with a new one for
            // the inner callback (same timeout ID = replace, not add).
            this->on_door_state([this](DoorState s) {
                if (s == DoorState::CLOSING) {
                    // this changes direction of the door on some openers, on others it stops it
                    this->toggle_door();
                    this->on_door_state([this](DoorState s) {
                        if (s == DoorState::STOPPED) {
                            this->toggle_door();
                        }
                    });
                }
            });
        }
    } else if (action == DoorAction::CLOSE) {
        if (this->host_()->door_state == DoorState::OPEN) {
            this->toggle_door();
        } else if (this->host_()->door_state == DoorState::OPENING) {
            this->toggle_door(); // this switches to stopped
            // another toggle needed to close
            this->on_door_state([this](DoorState s) {
                if (s == DoorState::STOPPED) {
                    this->toggle_door();
                }
            });
        } else if (this->host_()->door_state == DoorState::STOPPED) {
            this->toggle_door();
        }
    } else if (action == DoorAction::STOP) {
        if (this->host_()->door_state == DoorState::OPENING) {
            this->toggle_door();
        } else if (this->host_()->door_state == DoorState::CLOSING) {
            this->toggle_door(); // this switches to opening

            // another toggle needed to stop
            this->on_door_state([this](DoorState s) {
                if (s == DoorState::OPENING) {
                    this->toggle_door();
                }
            });
        }
    }
}

template <typename Host>
void Secplus1Door<Host>::toggle_door()
{
    this->host_()->enqueue_transmit(CommandType::TOGGLE_DOOR_PRESS);
    if (!this->host_()->flags_.is_0x37_panel) {
        this->host_()->enqueue_transmit(CommandType::QUERY_DOOR_STATUS, millis() + 600);
    }
    if (this->host_()->door_state == DoorState::STOPPED || this->host_()->door_state == DoorState::OPEN || this->host_()->door_state == DoorState::CLOSED) {
        this->set_door_moving(true);
    }
}

template <typename Host>
void Secplus1Door<Host>::door_status_received(uint8_t resp)
{
    DoorState door_state;
    auto val = resp & 0x7;
    // 000 0x0 stopped
    // 001 0x1 opening, e.g. 0x01 / 0x11 (0x51 is closed at rest on some openers, #582)
    // 010 0x2 open
    // 100 0x4 closing
    // 101 0x5 closed
    // 110 0x6 stopped

    if (val == 0x2) {
        door_state = DoorState::OPEN;
    } else if (val == 0x5) {
        door_state = DoorState::CLOSED;
    } else if (val == 0x0 || val == 0x6) {
        door_state = DoorState::STOPPED;
    } else if (val == 0x1) {
        door_state = (resp == 0x51) ? DoorState::CLOSED : DoorState::OPENING;
    } else if (val == 0x4) {
        door_state = DoorState::CLOSING;
    } else {
        door_state = DoorState::UNKNOWN;
    }

    if ((resp >= 0x30 && resp <= 0x3A) || door_state == DoorState::UNKNOWN) {
        ESP_LOG1(TAG, "Invalid door status: %02X", resp);
        return;
    }

    if (this->host_()->maybe_door_state != door_state) {
        this->host_()->on_door_state_.trigger(door_state);
    }

    if (!this->host_()->flags_.is_0x37_panel && door_state != this->host_()->maybe_door_state) {
        this->host_()->maybe_door_state = door_state;
        ESP_LOG1(TAG, "Door maybe %s, awaiting confirm", LOG_STR_ARG(DoorState_to_string(door_state)));
    } else {
        this->host_()->maybe_door_state = door_state;
        this->host_()->door_state = door_state;
        if (this->host_()->door_state == DoorState::STOPPED || this->host_()->door_state == DoorState::OPEN || this->host_()->door_state == DoorState::CLOSED) {
            this->set_door_moving(false);
        } else if (this->host_()->door_state == DoorState::OPENING || this->host_()->door_state == DoorState::CLOSING) {
            this->set_door_moving(true);
        }
        this->host_()->ratgdo_->received(door_state);
    }
}

} // namespace esphome::ratgdo::secplus1

#endif // RATGDO_SECPLUS1_DOOR_IMPL
