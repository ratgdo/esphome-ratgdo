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

template<typename Host> inline void ESPHOME_ALWAYS_INLINE Secplus1Panel<Host>::start_panel_search_() {
  if constexpr (EMULATE_WALL_PANEL != EmulateWallPanel::NEVER) {
    if (this->wall_panel_emulation_state_ != WallPanelEmulationState::PANEL_SEEN) {
      this->wall_panel_emulation_state_ = WallPanelEmulationState::WAITING;
    }
    this->wall_panel_emulation_start_.set(millis());
    this->late_panel_ = {};
    this->host_()->parent_()->cancel_timeout(TIMEOUT_WALL_PANEL_EMULATION);
    this->wall_panel_emulation_();
  }
}

template<typename Host> void Secplus1Panel<Host>::wall_panel_emulation_(size_t index) {
  auto &host = *this->host_();
  if (this->wall_panel_emulation_state_ == WallPanelEmulationState::WAITING) {
#ifdef RATGDO_FORCE_WALL_PANEL_EMULATION
    ESP_LOGD(TAG, "Forced wall panel emulation mode.");
    // The first byte still waits for the next check, so the opener has settled after boot
    this->wall_panel_emulation_state_ = WallPanelEmulationState::RUNNING;
#else
    ESP_LOGD(TAG, "Looking for security+ 1.0 wall panel...");

    if (this->wall_panel_emulation_start_.age(millis()) > PANEL_SEARCH_MS) {
      ESP_LOGD(TAG, "No wall panel detected. Switching to emulation mode.");
      this->wall_panel_emulation_state_ = WallPanelEmulationState::RUNNING;
    }
#endif

    host.parent_()->set_timeout(TIMEOUT_WALL_PANEL_EMULATION, PANEL_CHECK_MS,
                                [this] { this->wall_panel_emulation_(); });
    return;
  } else if (this->wall_panel_emulation_state_ == WallPanelEmulationState::RUNNING) {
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
    host.parent_()->set_timeout(TIMEOUT_WALL_PANEL_EMULATION, EMULATION_SLOT_MS,
                                [this, index] { this->wall_panel_emulation_(index); });
  }
}

template<typename Host> inline void ESPHOME_ALWAYS_INLINE Secplus1Panel<Host>::panel_poll_heard_(bool state_known) {
  if (this->emulating()) {
    if (++this->late_panel_.polls == LATE_PANEL_POLLS) {
      this->panel_seen_();
    }
  } else if (this->wall_panel_emulation_state_ == WallPanelEmulationState::WAITING && state_known) {
    this->panel_seen_();
  }
}

template<typename Host> void Secplus1Panel<Host>::panel_seen_() {
  if constexpr (EMULATE_WALL_PANEL == EmulateWallPanel::AUTO) {
    ESP_LOGD(TAG, "Wall panel detected");
    this->wall_panel_emulation_state_ = WallPanelEmulationState::PANEL_SEEN;
  }
}

}  // namespace esphome::ratgdo::secplus1

#endif  // RATGDO_SECPLUS1_PANEL_IMPL
