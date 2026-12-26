#pragma once

// Definitions for Secplus1Panel (secplus1_panel.h). secplus1.cpp defines RATGDO_SECPLUS1_PANEL_IMPL and
// includes this once; the guard keeps it out of the main.cpp ESPHome generates, which includes every
// header in the component. The including file supplies TAG, TIMEOUT_WALL_PANEL_EMULATION, the ESP_LOG
// macros and millis().
// Host supplies do_transmit_if_pending_(), send_byte(), poll_slot_taken() and parent_(), the hub, with
// set_timeout() and cancel_timeout().

#ifdef RATGDO_SECPLUS1_PANEL_IMPL

#include "secplus1_panel.h"

#include <iterator>

namespace esphome::ratgdo::secplus1 {

template<typename Host> inline void ESPHOME_ALWAYS_INLINE Secplus1Panel<Host>::start_search_() {
  if constexpr (EMULATE_WALL_PANEL != EmulateWallPanel::NEVER) {
    if (this->emulation_state_ != WallPanelEmulationState::PANEL_SEEN) {
      this->emulation_state_ = WallPanelEmulationState::WAITING;
    }
    this->search_start_.set(millis());
    this->late_panel_ = {};
    this->host_()->parent_()->cancel_timeout(TIMEOUT_WALL_PANEL_EMULATION);
    this->panel_step_();
  }
}

template<typename Host> void Secplus1Panel<Host>::panel_step_(size_t index) {
  if (this->emulation_state_ == WallPanelEmulationState::PANEL_SEEN) {
    return;
  }
  auto &host = *this->host_();
  uint32_t delay = EMULATION_SLOT_MS;
  if (this->emulation_state_ == WallPanelEmulationState::WAITING) {
    delay = PANEL_CHECK_MS;
    if constexpr (EMULATE_WALL_PANEL == EmulateWallPanel::ALWAYS) {
      ESP_LOGD(TAG, "Forced wall panel emulation mode.");
      // The first byte still waits for the next check, so the opener has settled after boot
      this->emulation_state_ = WallPanelEmulationState::RUNNING;
    } else {
      ESP_LOGD(TAG, "Looking for security+ 1.0 wall panel...");

      if (this->search_start_.age(millis()) > PANEL_SEARCH_MS) {
        ESP_LOGD(TAG, "No wall panel detected. Switching to emulation mode.");
        this->emulation_state_ = WallPanelEmulationState::RUNNING;
      }
    }
  } else {
    if (this->late_panel_.window_slots-- == 0) {
      this->late_panel_ = {.window_slots = LATE_PANEL_WINDOW - 1, .polls = 0};
    }
    if (index >= SECPLUS1_POLLS_START && host.do_transmit_if_pending_()) {
      // A queued byte took the poll's slot: the polls come a slot later
      host.poll_slot_taken();
    } else {
      host.send_byte(progmem_read_byte(&SECPLUS1_STATES[index]));
      index += 1;
      if (index == std::size(SECPLUS1_STATES)) {
        index = SECPLUS1_POLLS_START;
      }
    }
  }
  host.parent_()->set_timeout(TIMEOUT_WALL_PANEL_EMULATION, delay, [this, index] { this->panel_step_(index); });
}

template<typename Host> inline void ESPHOME_ALWAYS_INLINE Secplus1Panel<Host>::panel_poll_heard_(bool state_known) {
  if constexpr (EMULATE_WALL_PANEL == EmulateWallPanel::AUTO) {
    if (this->emulating()) {
      if (++this->late_panel_.polls == LATE_PANEL_POLLS) {
        this->panel_seen_();
      }
    } else if (this->emulation_state_ == WallPanelEmulationState::WAITING && state_known) {
      this->panel_seen_();
    }
  }
}

template<typename Host> void Secplus1Panel<Host>::panel_seen_() {
  if constexpr (EMULATE_WALL_PANEL == EmulateWallPanel::AUTO) {
    ESP_LOGD(TAG, "Wall panel detected");
    this->emulation_state_ = WallPanelEmulationState::PANEL_SEEN;
  }
}

}  // namespace esphome::ratgdo::secplus1

#endif  // RATGDO_SECPLUS1_PANEL_IMPL
