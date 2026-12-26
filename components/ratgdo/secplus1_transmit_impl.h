#pragma once

// Definitions for Secplus1Transmit (secplus1_transmit.h). secplus1.cpp defines
// RATGDO_SECPLUS1_TRANSMIT_IMPL and includes this once; the guard keeps it out of the main.cpp
// ESPHome generates, which includes every header in the component. The including file supplies
// millis() and TAG.
// Host supplies last_rx_, flags_.is_0x37_panel, emulating(), enqueue_transmit_() (this one, or one that
// calls it), door_press_ruled_out(), on_send() and send_byte().

#ifdef RATGDO_SECPLUS1_TRANSMIT_IMPL

#include "secplus1_transmit.h"

namespace esphome::ratgdo::secplus1 {

bool TxQueue::add(TxCommand added) {
  if (this->count_ >= SIZE) {
    return false;
  }
  uint8_t i = this->count_++;
  for (; i > 0 && due_by(this->entries_[i - 1].time, added.time); i--) {
    this->entries_.set(i, this->entries_[i - 1]);
  }
  this->entries_.set(i, added);
  return true;
}

void TxQueue::remove(CommandType request) {
  uint8_t kept = 0;
  for (uint8_t i = 0; i < this->count_; i++) {
    const TxCommand entry = this->entries_[i];
    if (entry.request != request) {
      this->entries_.set(kept++, entry);
    }
  }
  this->count_ = kept;
}

template<typename Host> void Secplus1Transmit<Host>::enqueue_transmit_(CommandType cmd) {
  this->enqueue_transmit_(cmd, millis());
}

template<typename Host> void Secplus1Transmit<Host>::enqueue_transmit_(CommandType cmd, uint32_t time) {
  if (!this->pending_tx_.add({cmd, time})) {
    ESP_LOGW(TAG, "Queue full, dropping 0x%02x", static_cast<uint8_t>(cmd));
  }
}

template<typename Host> optional<CommandType> Secplus1Transmit<Host>::due_front_() {
  if (this->pending_tx_.empty()) {
    return {};
  }
  const TxCommand cmd = this->pending_tx_.front();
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
  this->pending_tx_.pop();
  this->host_()->on_send(cmd.value());
  // A press sets it and its release clears it: settle_front_() lets no second press out in between
  this->held_ ^= held_bit(cmd.value());
  this->enqueue_command_pair_(cmd.value());
  this->host_()->send_byte(static_cast<uint8_t>(cmd.value()));
  return true;
}

template<typename Host> void Secplus1Transmit<Host>::enqueue_command_pair_(CommandType cmd) {
  auto &host = *this->host_();
  auto now = millis();
  CommandType release;
  uint32_t delay;
  if (cmd == CommandType::TOGGLE_DOOR_PRESS) {
    release = CommandType::TOGGLE_DOOR_RELEASE;
    delay = DOOR_HOLD_MS;
    if (!host.flags_.is_0x37_panel) {
      host.enqueue_transmit_(CommandType::QUERY_DOOR_STATUS, now + STATUS_AFTER_PRESS_MS);
    }
  } else if (cmd == CommandType::TOGGLE_LIGHT_PRESS) {
    // Some openers turn the light back off (or on) about a second after a press with a single
    // release; a wall panel keeps sending the release, so send it LIGHT_RELEASES times
    release = CommandType::TOGGLE_LIGHT_RELEASE;
    delay = LIGHT_RELEASES * LIGHT_RELEASE_SPACING;
    for (uint32_t at = LIGHT_RELEASE_SPACING; at < delay; at += LIGHT_RELEASE_SPACING) {
      host.enqueue_transmit_(release, now + at);
    }
  } else if (cmd == CommandType::TOGGLE_LOCK_PRESS) {
    release = CommandType::TOGGLE_LOCK_RELEASE;
    delay = LOCK_HOLD_MS;
  } else {
    return;
  }
  host.enqueue_transmit_(release, now + delay);
}

template<typename Host> optional<CommandType> Secplus1Transmit<Host>::settle_front_() {
  // More than one press can have to wait
  while (auto cmd = this->due_front_()) {
    if (*cmd == CommandType::TOGGLE_DOOR_PRESS && this->host_()->door_press_ruled_out()) {
      continue;  // it has left the queue
    }
    if (is_release(*cmd) || !(this->held_ & held_bit(*cmd))) {
      return cmd;
    }
    this->pending_tx_.pop();
    this->enqueue_transmit_(*cmd, millis() + PRESS_RETRY_MS);
  }
  return {};
}

template<typename Host> void Secplus1Transmit<Host>::transmit_if_due_() {
  auto &host = *this->host_();
  auto tx_cmd = this->settle_front_();
  const uint32_t now = millis();
  if ((now - this->last_tx_) > TX_GAP_MS && (now - host.last_rx_) > RX_QUIET_MS && tx_cmd &&
      !(host.flags_.is_0x37_panel && tx_cmd.value() == CommandType::TOGGLE_LOCK_PRESS) && !host.emulating()) {
    this->do_transmit_if_pending_();
  }
}

}  // namespace esphome::ratgdo::secplus1

#endif  // RATGDO_SECPLUS1_TRANSMIT_IMPL
