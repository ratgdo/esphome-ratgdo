#pragma once

// Definitions for Secplus2Door (secplus2_door.h). secplus2.cpp defines RATGDO_SECPLUS2_DOOR_IMPL and
// includes this once; the guard keeps it out of the main.cpp ESPHome generates, which includes every
// header in the component. The including file supplies TAG and the ESP_LOG macros. Host supplies
// flags_.transmit_pending, on_command_sent_, send_command(Command, IncrementRollingCode) and
// ratgdo_ (received() for each state, ttc_state, set_timeout(), cancel_timeout()). The including file
// also makes scheduler_ids visible.

#ifdef RATGDO_SECPLUS2_DOOR_IMPL

#include "secplus2_door.h"

namespace esphome::ratgdo::secplus2 {

template <typename Host>
void Secplus2Door<Host>::door_action(DoorAction action)
{
    if (action == DoorAction::UNKNOWN) {
        return;
    }
    this->door_command(action);
}

template <typename Host>
void Secplus2Door<Host>::door_command(DoorAction action)
{
    this->send_command(Command(CommandType::DOOR_ACTION, static_cast<uint8_t>(action), 1, 1), IncrementRollingCode::NO, [this, action]() {
        this->host_()->ratgdo_->set_timeout(150, [this, action] {
            this->host_()->send_command(Command(CommandType::DOOR_ACTION, static_cast<uint8_t>(action), 0, 1));
        });
    });
}

template <typename Host>
void Secplus2Door<Host>::status_received(const Command& cmd)
{
    this->host_()->ratgdo_->received(to_DoorState(cmd.nibble, DoorState::UNKNOWN));
    this->host_()->ratgdo_->received(to_LightState((cmd.byte2 >> 1) & 1, LightState::UNKNOWN));
    this->host_()->ratgdo_->received(to_LockState((cmd.byte2 & 1), LockState::UNKNOWN));
    // ESP_LOGD(TAG, "Obstruction: reading from byte2, bit2, status=%d", ((byte2 >> 2) & 1) == 1);
    this->host_()->ratgdo_->received(to_ObstructionState((cmd.byte1 >> 6) & 1, ObstructionState::UNKNOWN));
    this->host_()->ratgdo_->received(to_LearnState((cmd.byte2 >> 5) & 1, LearnState::UNKNOWN));
}

template <typename Host>
void Secplus2Door<Host>::set_ttc_hold(bool hold)
{
    auto& ttc_state = this->host_()->ratgdo_->ttc_state;
    const bool enabled = ttc_is_enabled(*ttc_state);
    if (!enabled || (*ttc_state == TtcState::TTC_ENABLED_HOLDING) == hold) {
        if (!enabled) {
            ESP_LOGD(TAG, "TTC hold not sent: TTC state is %s", LOG_STR_ARG(TtcState_to_string(*ttc_state)));
        }
        // Nothing to send: publish the reported state again so the switch goes back to it
        ttc_state.notify();
        return;
    }
    // byte1 4 is what an 880LM wall control sends for both HOLD and REL, so it toggles (5 would
    // disable TTC); nibble 1, as the wall control sends it
    this->host_()->send_command(Command(CommandType::TTC_ACTION, 1, 0x04));
    // The switch follows only what the opener reports, so ask for the new state
    this->host_()->ratgdo_->set_timeout(TIMEOUT_TTC_STATE_QUERY, TTC_TOGGLE_QUERY_MS, [this] { this->query_ttc_state(); });
}

template <typename Host>
void Secplus2Door<Host>::sync_ttc_state(uint8_t sync_try)
{
    if (sync_try == 0 && *this->host_()->ratgdo_->ttc_state == TtcState::TTC_UNKNOWN) {
        this->query_ttc_state();
    }
}

template <typename Host>
void Secplus2Door<Host>::query_ttc_state(uint8_t tries)
{
    // A query dropped on a busy line or not answered goes again, until a TTC_STATE arrives
    this->host_()->send_command(Command(CommandType::TTC_GET_STATE, 1));
    if (tries > 1) {
        this->host_()->ratgdo_->set_timeout(TIMEOUT_TTC_STATE_QUERY, TTC_QUERY_RETRY_MS, [this, tries] { this->query_ttc_state(tries - 1); });
    }
}

template <typename Host>
void Secplus2Door<Host>::ttc_state_received(const Command& cmd)
{
    // A wall control acknowledges a broadcast with 0x01, which is not a state
    auto state = to_TtcState(cmd.byte1, TtcState::TTC_UNKNOWN);
    if (state == TtcState::TTC_UNKNOWN) {
        return;
    }
    this->host_()->ratgdo_->cancel_timeout(TIMEOUT_TTC_STATE_QUERY);
    this->host_()->ratgdo_->received(state);
}

} // namespace esphome::ratgdo::secplus2

#endif // RATGDO_SECPLUS2_DOOR_IMPL
