#pragma once

// Definitions for Secplus1Transmit (secplus1_transmit.h). secplus1.cpp defines
// RATGDO_SECPLUS1_TRANSMIT_IMPL and includes this once; the guard keeps it out of the main.cpp
// ESPHome generates, which includes every header in the component. The including file supplies
// millis().
// Host supplies pending_tx_ (a priority_queue of TxCommand ordered by FirstToSend), last_tx_,
// last_rx_, flags_ (is_0x37_panel, held), emulating(), enqueue_transmit_() (this one,
// or one that calls it), take_cancelled(), on_send() and send_byte().

#ifdef RATGDO_SECPLUS1_TRANSMIT_IMPL

#include "secplus1_transmit.h"

namespace esphome::ratgdo::secplus1 {

template <typename Host>
void Secplus1Transmit<Host>::enqueue_transmit_(CommandType cmd)
{
    this->host_()->pending_tx_.push(TxCommand { cmd, millis() });
}

template <typename Host>
void Secplus1Transmit<Host>::enqueue_transmit_(CommandType cmd, uint32_t time)
{
    this->host_()->pending_tx_.push(TxCommand { cmd, time });
}

template <typename Host>
optional<CommandType> Secplus1Transmit<Host>::next_to_send_()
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
bool Secplus1Transmit<Host>::do_transmit_if_pending_()
{
    // The emulation's slot timer can run before loop() has settled the front
    auto cmd = this->settle_front_();
    if (!cmd) {
        return false;
    }
    this->host_()->pending_tx_.pop();
    this->host_()->on_send(cmd.value());
    // A press sets it and its release clears it: settle_front_() lets no second press out in between
    this->host_()->flags_.held ^= held_bit(cmd.value());
    this->host_()->enqueue_command_pair_(cmd.value());
    this->host_()->send_byte(static_cast<uint8_t>(cmd.value()));
    return true;
}

template <typename Host>
void Secplus1Transmit<Host>::enqueue_command_pair_(CommandType cmd)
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
            this->host_()->enqueue_transmit_(release, now + at);
        }
    } else if (cmd == CommandType::TOGGLE_LOCK_PRESS) {
        release = CommandType::TOGGLE_LOCK_RELEASE;
        delay = 3500;
    } else {
        return;
    }
    this->host_()->enqueue_transmit_(release, now + delay);
}

template <typename Host>
optional<CommandType> Secplus1Transmit<Host>::settle_front_()
{
    // More than one press can be cancelled or have to wait
    while (auto cmd = this->host_()->next_to_send_()) {
        const bool cancelled = this->host_()->take_cancelled(*cmd);
        if (!cancelled && (is_release(*cmd) || !(this->host_()->flags_.held & held_bit(*cmd)))) {
            return cmd;
        }
        this->host_()->pending_tx_.pop();
        if (!cancelled) {
            this->enqueue_transmit_(*cmd, millis() + 10);
        }
    }
    return { };
}

template <typename Host>
void Secplus1Transmit<Host>::transmit_if_due_()
{
    auto tx_cmd = this->settle_front_();
    const uint32_t now = millis();
    if (
        (now - this->host_()->last_tx_) > 200 && // don't send twice in a period
        (now - this->host_()->last_rx_) > 50 && // time to send it
        tx_cmd && // have pending command
        !(this->host_()->flags_.is_0x37_panel && tx_cmd.value() == CommandType::TOGGLE_LOCK_PRESS) && !this->host_()->emulating()) {
        this->host_()->do_transmit_if_pending_();
    }
}

} // namespace esphome::ratgdo::secplus1

#endif // RATGDO_SECPLUS1_TRANSMIT_IMPL
