#pragma once

// Definitions for Secplus1Transmit (secplus1_transmit.h). secplus1.cpp defines
// RATGDO_SECPLUS1_TRANSMIT_IMPL and includes this once; the guard keeps it out of the main.cpp
// ESPHome generates, which includes every header in the component. The including file supplies
// millis() and TAG.
// Host supplies pending_tx_ (a TxQueue), last_tx_, last_rx_, flags_ (is_0x37_panel, held), emulating(),
// enqueue_transmit_() (this one, or one that calls it), take_cancelled(), on_send() and send_byte().

#ifdef RATGDO_SECPLUS1_TRANSMIT_IMPL

#include "secplus1_transmit.h"

namespace esphome::ratgdo::secplus1 {

bool TxQueue::add(TxCommand added) {
  const uint8_t room = added.request == CommandType::QUERY_DOOR_STATUS ? SIZE - PRESSES_AND_RELEASES : SIZE;
  if (this->count_ >= room) {
    return false;
  }
  uint8_t i = this->count_++;
  for (; i > 0 && due_by(this->entries_[i - 1].time, added.time); i--) {
    this->entries_[i] = this->entries_[i - 1];
  }
  this->entries_[i] = added;
  return true;
}

template<typename Host> void Secplus1Transmit<Host>::enqueue_transmit_(CommandType cmd) {
  this->enqueue_transmit_(cmd, millis());
}

template<typename Host> void Secplus1Transmit<Host>::enqueue_transmit_(CommandType cmd, uint32_t time) {
  if (!this->host_()->pending_tx_.add({cmd, time})) {
    ESP_LOGW(TAG, "Queue full, dropping QUERY_DOOR_STATUS");
  }
}

template<typename Host> optional<CommandType> Secplus1Transmit<Host>::due_front_() {
  if (this->host_()->pending_tx_.empty()) {
    return {};
  }
  const TxCommand &cmd = this->host_()->pending_tx_.front();
  if (!due_by(cmd.time, millis())) {
    return {};
  }
  return cmd.request;
}

template<typename Host> bool Secplus1Transmit<Host>::do_transmit_if_pending_() {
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

template<typename Host> void Secplus1Transmit<Host>::enqueue_command_pair_(CommandType cmd) {
  auto now = millis();
  CommandType release;
  uint32_t delay;
  if (cmd == CommandType::TOGGLE_DOOR_PRESS) {
    release = CommandType::TOGGLE_DOOR_RELEASE;
    delay = DOOR_HOLD_MS;
    if (!this->host_()->flags_.is_0x37_panel) {
      this->host_()->enqueue_transmit_(CommandType::QUERY_DOOR_STATUS, now + STATUS_AFTER_PRESS_MS);
    }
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
    delay = LOCK_HOLD_MS;
  } else {
    return;
  }
  this->host_()->enqueue_transmit_(release, now + delay);
}

template<typename Host> optional<CommandType> Secplus1Transmit<Host>::settle_front_() {
  // More than one press can be cancelled or have to wait
  while (auto cmd = this->host_()->due_front_()) {
    const bool cancelled = this->host_()->take_cancelled(*cmd);
    if (!cancelled && (is_release(*cmd) || !(this->host_()->flags_.held & held_bit(*cmd)))) {
      return cmd;
    }
    this->host_()->pending_tx_.pop();
    if (!cancelled) {
      this->enqueue_transmit_(*cmd, millis() + PRESS_RETRY_MS);
    }
  }
  return {};
}

template<typename Host> void Secplus1Transmit<Host>::transmit_if_due_() {
  auto tx_cmd = this->settle_front_();
  const uint32_t now = millis();
  if ((now - this->host_()->last_tx_) > TX_GAP_MS && (now - this->host_()->last_rx_) > RX_QUIET_MS &&
      tx_cmd &&  // have pending command
      !(this->host_()->flags_.is_0x37_panel && tx_cmd.value() == CommandType::TOGGLE_LOCK_PRESS) &&
      !this->host_()->emulating()) {
    this->host_()->do_transmit_if_pending_();
  }
}

}  // namespace esphome::ratgdo::secplus1

#endif  // RATGDO_SECPLUS1_TRANSMIT_IMPL
