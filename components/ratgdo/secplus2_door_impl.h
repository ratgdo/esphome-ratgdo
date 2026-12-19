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
    if (host->flags_.ttc_toggle_outstanding) {
        // One request at a time: a second toggle before the first shows would undo it
        ESP_LOGW(TAG, "TTC hold not sent: the last request is not finished");
        host->ratgdo_->ttc_state.notify();
        return;
    }
    host->flags_.ttc_hold_requested = hold;
    if (!this->ttc_enabled_or_warn(*host->ratgdo_->ttc_state)) {
        // Publish the reported state again so the switch goes back to it
        host->ratgdo_->ttc_state.notify();
        return;
    }
    // The reported state can be stale (a HOLD or REL at the wall control is not broadcast at once),
    // and a toggle sent on it could do the opposite of the request, so ask first and decide on the
    // reply, even when the request seems to match already
    host->flags_.ttc_toggle_outstanding = true;
    host->flags_.ttc_awaiting_state = false;
    host->flags_.ttc_toggle_sent = false;
    this->query_ttc_hold(TTC_QUERY_TRIES);
}

template <typename Host>
bool Secplus2Door<Host>::ttc_enabled_or_warn(TtcState state)
{
    if (ttc_is_enabled(state)) {
        return true;
    }
    ESP_LOGW(TAG, "TTC hold not sent: TTC state is %s", LOG_STR_ARG(TtcState_to_string(state)));
    return false;
}

template <typename Host>
bool Secplus2Door<Host>::ttc_toggle_needed()
{
    auto* host = this->host_();
    const TtcState state = *host->ratgdo_->ttc_state;
    if (!this->ttc_enabled_or_warn(state)) {
        return false;
    }
    return (state == TtcState::TTC_ENABLED_HOLDING) != host->flags_.ttc_hold_requested;
}

template <typename Host>
void Secplus2Door<Host>::end_ttc_toggle()
{
    // The switch goes back to the reported state
    auto* host = this->host_();
    host->flags_.ttc_toggle_outstanding = false;
    host->flags_.ttc_awaiting_state = false;
    host->ratgdo_->cancel_timeout(TIMEOUT_TTC_HOLD);
    host->ratgdo_->ttc_state.notify();
}

template <typename Host>
void Secplus2Door<Host>::query_ttc_hold(uint8_t tries)
{
    // ttc_state_received() goes on from here once a TTC_STATE arrives
    if (tries == 0) {
        ESP_LOGW(TAG, "TTC hold not sent: no TTC state reply");
        this->end_ttc_toggle();
        return;
    }
    const uint32_t delay = this->send_ttc_query(tries, true);
    this->host_()->ratgdo_->set_timeout(TIMEOUT_TTC_HOLD, delay, [this, tries] { this->query_ttc_hold(tries); });
}

template <typename Host>
uint32_t Secplus2Door<Host>::send_ttc_query(uint8_t& tries, bool decides_hold)
{
    if (this->host_()->flags_.door_release_pending) {
        return TTC_DEFER_MS;
    }
    tries--;
    if (decides_hold && !this->host_()->flags_.transmit_pending) {
        // Only a TTC_STATE read after the query went out is fresh. Secplus2::loop() sends before it
        // reads, so that is any read after on_sent.
        this->send_command(Command(CommandType::TTC_GET_STATE, 1), IncrementRollingCode::YES, [this] {
            this->host_()->flags_.ttc_awaiting_state = this->host_()->flags_.ttc_toggle_outstanding;
        });
    } else {
        // On a busy line this logs that the query was dropped, as for any command
        this->host_()->send_command(Command(CommandType::TTC_GET_STATE, 1));
    }
    return TTC_QUERY_RETRY_MS;
}

template <typename Host>
void Secplus2Door<Host>::send_ttc_toggle()
{
    // Decided on the fresh state just read
    if (!this->ttc_toggle_needed()) {
        this->end_ttc_toggle();
        return;
    }
    if (this->host_()->flags_.door_release_pending) {
        // Wait for the release (see send_ttc_query())
        this->host_()->ratgdo_->set_timeout(TIMEOUT_TTC_HOLD, TTC_DEFER_MS, [this] { this->send_ttc_toggle(); });
        return;
    }
    // Secplus2::loop() reads only once nothing waits for the line, so send_command() should not
    // drop the toggle; if it would, end the request rather than wait for an on_sent that never comes
    if (this->host_()->flags_.transmit_pending) {
        ESP_LOGW(TAG, "TTC hold toggle not sent: the line is busy");
        this->end_ttc_toggle();
        return;
    }
    // If it meets a busy line itself it waits in the transmit slot, as every command does, and the
    // request stays outstanding until it goes out, so on_sent below always belongs to it.
    // byte1 4 is what an 880LM wall control sends for both HOLD and REL, so it toggles (5 would
    // disable TTC); nibble 1, as the wall control sends it
    this->send_command(Command(CommandType::TTC_ACTION, 1, 0x04), IncrementRollingCode::YES, [this] {
        // The switch follows only what the opener reports, so ask for the new state once it is out
        this->host_()->flags_.ttc_toggle_sent = true;
        this->host_()->flags_.ttc_state_seen = false;
        this->host_()->ratgdo_->set_timeout(TIMEOUT_TTC_HOLD, TTC_TOGGLE_QUERY_MS, [this] { this->confirm_ttc_hold(TTC_QUERY_TRIES); });
    });
}

template <typename Host>
void Secplus2Door<Host>::confirm_ttc_hold(uint8_t tries)
{
    // ttc_state_received() ends this once the state shows the request
    if (tries == 0) {
        if (!this->host_()->flags_.ttc_state_seen) {
            ESP_LOGW(TAG, "TTC state queries after a hold toggle went unanswered");
        } else {
            ESP_LOGW(TAG, "TTC hold %s not confirmed: the opener reports %s", LOG_STR_ARG(this->host_()->flags_.ttc_hold_requested ? LOG_STR("on") : LOG_STR("off")),
                LOG_STR_ARG(TtcState_to_string(*this->host_()->ratgdo_->ttc_state)));
        }
        this->end_ttc_toggle();
        return;
    }
    const uint32_t delay = this->send_ttc_query(tries, false);
    this->host_()->ratgdo_->set_timeout(TIMEOUT_TTC_HOLD, delay, [this, tries] { this->confirm_ttc_hold(tries); });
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
    // A query dropped on a busy line or not answered goes again; ttc_state_received() ends this
    if (tries == 0) {
        ESP_LOGD(TAG, "TTC state queries at sync went unanswered; the opener may not have TTC");
        return;
    }
    const uint32_t delay = this->send_ttc_query(tries, false);
    this->host_()->ratgdo_->set_timeout(TIMEOUT_TTC_STATE_QUERY, delay, [this, tries] { this->query_ttc_state(tries); });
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
    host->ratgdo_->cancel_timeout(TIMEOUT_TTC_STATE_QUERY);
    host->ratgdo_->received(state);
    if (!host->flags_.ttc_toggle_outstanding) {
        return;
    }
    if (host->flags_.ttc_awaiting_state) {
        // The fresh state a hold request waits for: toggle only if it still differs
        host->flags_.ttc_awaiting_state = false;
        host->ratgdo_->cancel_timeout(TIMEOUT_TTC_HOLD);
        this->send_ttc_toggle();
        return;
    }
    if (!host->flags_.ttc_toggle_sent) {
        return; // read before the query went out: it decides nothing
    }
    // An unchanged report can come before a toggle takes effect, so only the requested state ends
    // the request
    host->flags_.ttc_state_seen = true;
    if ((state == TtcState::TTC_ENABLED_HOLDING) != host->flags_.ttc_hold_requested) {
        return;
    }
    host->flags_.ttc_toggle_outstanding = false;
    host->ratgdo_->cancel_timeout(TIMEOUT_TTC_HOLD);
}

} // namespace esphome::ratgdo::secplus2

#endif // RATGDO_SECPLUS2_DOOR_IMPL
