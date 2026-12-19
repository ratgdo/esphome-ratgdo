#pragma once

// Definitions for Secplus2Door (secplus2_door.h). secplus2.cpp defines RATGDO_SECPLUS2_DOOR_IMPL and
// includes this once; the guard keeps it out of the main.cpp ESPHome generates, which includes every
// header in the component. The including file supplies TAG and the ESP_LOG macros. Host supplies
// flags_.transmit_pending, on_command_sent_, send_command(Command, IncrementRollingCode) and
// ratgdo_ (received() for each state, ttc_state, set_timeout()). The including file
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
        this->host_()->flags_.door_release_pending = true;
        this->host_()->ratgdo_->set_timeout(150, [this, action] {
            this->host_()->flags_.door_release_pending = false;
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
    auto* host = this->host_();
    const TtcState state = *host->ratgdo_->ttc_state;
    if (!ttc_is_enabled(state)) {
        ESP_LOGW(TAG, "TTC hold not sent: TTC state is %s", LOG_STR_ARG(TtcState_to_string(state)));
        // Publish the reported state again so the switch goes back to it
        host->ratgdo_->ttc_state.notify();
        return;
    }
    // The reported state can be stale (a HOLD or REL at the wall control is not broadcast at once),
    // and a toggle sent on it could do the opposite of the request, so ask first. A newer request
    // replaces this one.
    host->flags_.ttc_hold_requested = hold;
    this->send_ttc_query(true);
}

template <typename Host>
void Secplus2Door<Host>::sync_ttc_state(uint8_t sync_try)
{
    if (sync_try == 0 && *this->host_()->ratgdo_->ttc_state == TtcState::TTC_UNKNOWN) {
        this->send_ttc_query(false);
    }
}

template <typename Host>
template <typename F>
bool Secplus2Door<Host>::ttc_send_deferred(F&& retry)
{
    if (!this->host_()->flags_.door_release_pending) {
        return false;
    }
    this->host_()->ratgdo_->set_timeout(TIMEOUT_TTC_SEND, TTC_DEFER_MS, std::forward<F>(retry));
    return true;
}

template <typename Host>
void Secplus2Door<Host>::send_ttc_query(bool hold_request)
{
    if (this->ttc_send_deferred([this, hold_request] { this->send_ttc_query(hold_request); })) {
        return;
    }
    auto* host = this->host_();
    if (host->flags_.transmit_pending) {
        // Dropped: nothing happens, and the switch stays on the reported state
        ESP_LOGD(TAG, "TTC state query not sent: the line is busy");
        if (hold_request) {
            host->ratgdo_->ttc_state.notify();
        }
        return;
    }
    // Only a TTC_STATE read after the query went out is fresh. Secplus2::loop() sends before it
    // reads, so that is any read after on_sent.
    this->send_command(Command(CommandType::TTC_GET_STATE, 1), IncrementRollingCode::YES, [this, hold_request] {
        if (hold_request) {
            this->host_()->flags_.ttc_awaiting_state = true;
        }
    });
}

template <typename Host>
void Secplus2Door<Host>::send_ttc_toggle()
{
    if (this->ttc_send_deferred([this] { this->send_ttc_toggle(); })) {
        return;
    }
    // byte1 4 is what an 880LM wall control sends for both HOLD and REL, so it toggles (5 would
    // disable TTC); nibble 1, as the wall control sends it
    this->host_()->send_command(Command(CommandType::TTC_ACTION, 1, 0x04));
}

template <typename Host>
void Secplus2Door<Host>::ttc_state_received(const Command& cmd)
{
    if (cmd.byte1 == 0x01) {
        return; // a wall control acknowledging a broadcast, not a state
    }
    auto state = to_TtcState(cmd.byte1, TtcState::TTC_UNKNOWN);
    if (state == TtcState::TTC_UNKNOWN) {
        ESP_LOGD(TAG, "Unknown TTC state 0x%02x", cmd.byte1);
        return;
    }
    auto* host = this->host_();
    host->ratgdo_->received(state);
    if (!host->flags_.ttc_awaiting_state) {
        return;
    }
    // The reply to a hold request's query: toggle once if it still differs, then forget the request
    host->flags_.ttc_awaiting_state = false;
    if (ttc_is_enabled(state) && (state == TtcState::TTC_ENABLED_HOLDING) != host->flags_.ttc_hold_requested) {
        this->send_ttc_toggle();
    } else {
        // Nothing to send: publish the reported state again so the switch goes back to it
        host->ratgdo_->ttc_state.notify();
    }
}

} // namespace esphome::ratgdo::secplus2

#endif // RATGDO_SECPLUS2_DOOR_IMPL
