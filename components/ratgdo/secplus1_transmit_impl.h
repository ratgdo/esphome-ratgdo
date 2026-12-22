#pragma once

// Definitions for Secplus1Transmit (secplus1_transmit.h). secplus1.cpp defines
// RATGDO_SECPLUS1_TRANSMIT_IMPL and includes this once; the guard keeps it out of the main.cpp
// ESPHome generates, which includes every header in the component. The including file supplies
// millis().
// Host supplies pending_tx_ (a priority_queue of TxCommand ordered by FirstToSend), last_tx_,
// last_rx_, flags_ (is_0x37_panel, held), wall_panel_emulation_state_, enqueue_transmit() (this one,
// or one that calls it), on_send() and transmit_byte().

#ifdef RATGDO_SECPLUS1_TRANSMIT_IMPL

#include "secplus1_transmit.h"

namespace esphome::ratgdo::secplus1 {

template <typename Host>
void Secplus1Transmit<Host>::enqueue_transmit(CommandType cmd)
{
    this->host_()->pending_tx_.push(TxCommand { cmd, millis() });
}

template <typename Host>
void Secplus1Transmit<Host>::enqueue_transmit(CommandType cmd, uint32_t time)
{
    this->host_()->pending_tx_.push(TxCommand { cmd, time });
}

template <typename Host>
optional<CommandType> Secplus1Transmit<Host>::pending_tx()
{
    if (this->host_()->pending_tx_.empty()) {
        return { };
    }
    auto cmd = this->host_()->pending_tx_.top();
    if (!due_by(cmd.time, millis())) {
        return { };
    }
    return cmd.request;
}

template <typename Host>
optional<CommandType> Secplus1Transmit<Host>::pop_pending_tx()
{
    auto cmd = this->host_()->pending_tx();
    if (cmd) {
        this->host_()->pending_tx_.pop();
    }
    return cmd;
}

template <typename Host>
bool Secplus1Transmit<Host>::do_transmit_if_pending()
{
    // The emulation's slot timer can run before loop() has settled the front
    this->settle_front_();
    auto cmd = this->host_()->pop_pending_tx();
    if (!cmd || !this->host_()->on_send(cmd.value())) {
        return false;
    }
    // A press sets it and its release clears it: settle_front_() lets no second press out in between
    this->host_()->flags_.held ^= held_bit_(cmd.value());
    this->host_()->enqueue_command_pair(cmd.value());
    this->host_()->transmit_byte(static_cast<uint32_t>(cmd.value()));
    return true;
}

template <typename Host>
void Secplus1Transmit<Host>::enqueue_command_pair(CommandType cmd)
{
    auto now = millis();
    CommandType release;
    uint32_t delay;
    if (cmd == CommandType::TOGGLE_DOOR_PRESS) {
        release = CommandType::TOGGLE_DOOR_RELEASE;
        delay = 500;
    } else if (cmd == CommandType::TOGGLE_LIGHT_PRESS) {
        // Some openers turn the light back off (or on) about a second after a press with a single
        // release; a wall panel keeps sending the release, so send it LIGHT_RELEASES times
        release = CommandType::TOGGLE_LIGHT_RELEASE;
        delay = LIGHT_RELEASES * LIGHT_RELEASE_SPACING;
        for (uint32_t at = LIGHT_RELEASE_SPACING; at < delay; at += LIGHT_RELEASE_SPACING) {
            this->host_()->enqueue_transmit(release, now + at);
        }
    } else if (cmd == CommandType::TOGGLE_LOCK_PRESS) {
        release = CommandType::TOGGLE_LOCK_RELEASE;
        delay = 3500;
    } else {
        return;
    }
    this->host_()->enqueue_transmit(release, now + delay);
}

template <typename Host>
void Secplus1Transmit<Host>::settle_front_()
{
    // More than one press can be cancelled or have to wait
    for (auto cmd = this->host_()->pending_tx(); cmd; cmd = this->host_()->pending_tx()) {
        const bool cancelled = this->host_()->send_cancelled(cmd.value());
        if (!cancelled && (is_release_(cmd.value()) || (this->host_()->flags_.held & held_bit_(cmd.value())) == 0)) {
            return;
        }
        this->host_()->pop_pending_tx();
        if (cancelled) {
            this->host_()->on_send(cmd.value());
        } else {
            this->enqueue_transmit(cmd.value(), millis() + 10);
        }
    }
}

template <typename Host>
void Secplus1Transmit<Host>::transmit_if_due()
{
    this->settle_front_();
    auto tx_cmd = this->host_()->pending_tx();
    if (
        (millis() - this->host_()->last_tx_) > 200 && // don't send twice in a period
        (millis() - this->host_()->last_rx_) > 50 && // time to send it
        tx_cmd && // have pending command
        !(this->host_()->flags_.is_0x37_panel && tx_cmd.value() == CommandType::TOGGLE_LOCK_PRESS) && this->host_()->wall_panel_emulation_state_ != WallPanelEmulationState::RUNNING) {
        this->host_()->do_transmit_if_pending();
    }
}

template <typename Host>
void Secplus1Transmit<Host>::toggle_lock()
{
    this->host_()->enqueue_transmit(CommandType::TOGGLE_LOCK_PRESS);
}

} // namespace esphome::ratgdo::secplus1

#endif // RATGDO_SECPLUS1_TRANSMIT_IMPL
