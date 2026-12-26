#pragma once

#ifdef PROTOCOL_SECPLUSV1

#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "short_time.h"

#include <cstddef>
#include <cstdint>

namespace esphome::ratgdo::secplus1 {

enum class WallPanelEmulationState : uint8_t {
  WAITING,
  RUNNING,
  PANEL_SEEN,  // until a restart
};

// The emulate_wall_panel option
enum class EmulateWallPanel : uint8_t {
  AUTO,
  ALWAYS,
  NEVER,
};
#ifdef RATGDO_FORCE_WALL_PANEL_EMULATION
inline constexpr EmulateWallPanel EMULATE_WALL_PANEL = EmulateWallPanel::ALWAYS;
#elif defined(RATGDO_NO_WALL_PANEL_EMULATION)
inline constexpr EmulateWallPanel EMULATE_WALL_PANEL = EmulateWallPanel::NEVER;
#else
inline constexpr EmulateWallPanel EMULATE_WALL_PANEL = EmulateWallPanel::AUTO;
#endif
inline constexpr WallPanelEmulationState EMULATION_AT_BOOT = EMULATE_WALL_PANEL == EmulateWallPanel::NEVER
                                                                 ? WallPanelEmulationState::PANEL_SEEN
                                                                 : WallPanelEmulationState::WAITING;

// The bytes an emulated wall panel sends: a startup burst, then the polls from SECPLUS1_POLLS_START on, repeated
static const uint8_t SECPLUS1_STATES[] PROGMEM = {0x35, 0x35, 0x35, 0x35, 0x33, 0x33, 0x53, 0x53, 0x38,
                                                  0x3A, 0x3A, 0x3A, 0x39, 0x38, 0x3A, 0x38, 0x3A, 0x39};
static constexpr size_t SECPLUS1_POLLS_START = 15;
static constexpr uint32_t EMULATION_SLOT_MS = 250;  // between two of them

// How long ratgdo looks for a wall panel before it emulates one, checking every PANEL_CHECK_MS
static constexpr uint32_t PANEL_SEARCH_MS = 35000;
static constexpr uint32_t PANEL_CHECK_MS = 2000;
static_assert(PANEL_SEARCH_MS + 2 * PANEL_CHECK_MS < UINT16_MAX, "its start is kept in 16 bits");

// A wall panel can start polling after emulation began. This many polls that ratgdo did not send, within
// LATE_PANEL_WINDOW slots of EMULATION_SLOT_MS, end the emulation; a panel sends about 12 in that time
static constexpr uint8_t LATE_PANEL_POLLS = 5;
static constexpr uint8_t LATE_PANEL_WINDOW = 12;
static_assert(LATE_PANEL_POLLS < 16 && LATE_PANEL_WINDOW <= 16, "both are counted in 4 bits");

// The wall panel of Secplus1: the search for one after boot, and the panel ratgdo emulates if there is none. The
// opener answers only a panel's polls, so without one it tells nothing. Once a panel was seen nothing emulates one
// until a restart: one that went silent has a wiring problem.
// Split out so unit tests can build it against a fake host, as Secplus1Door is. Host is the class
// that derives from this one (CRTP): Secplus1 on the device. The definitions are in
// secplus1_panel_impl.h, compiled once in secplus1.cpp.
template<typename Host> class Secplus1Panel {
 public:
  bool emulating() {
    return EMULATE_WALL_PANEL != EmulateWallPanel::NEVER &&
           this->wall_panel_emulation_state_ == WallPanelEmulationState::RUNNING;
  }

 protected:
  // If neither the door nor the light state comes in from a wall panel's polls and no panel starts up within
  // PANEL_SEARCH_MS, emulate one. emulate_wall_panel "always" skips the search; "never" starts as if a panel was seen
  inline void ESPHOME_ALWAYS_INLINE start_panel_search_();
  // The next check of the search, or the emulated panel's next slot, which sends byte index of SECPLUS1_STATES
  void wall_panel_emulation_(size_t index = 0);
  // A poll that ratgdo did not send: a wall panel's, or noise. During the search a panel is there once
  // the door or light state is known, while emulating after LATE_PANEL_POLLS of them
  inline void ESPHOME_ALWAYS_INLINE panel_poll_heard_(bool state_known);
  // A door release that ratgdo did not send: during the search it is a panel that starts up
  inline void ESPHOME_ALWAYS_INLINE panel_release_heard_() {
    if (this->wall_panel_emulation_state_ == WallPanelEmulationState::WAITING) {
      this->panel_seen_();
    }
  }
  // There is a wall panel: ratgdo does not emulate one until it restarts
  void panel_seen_();

  Host *host_() { return static_cast<Host *>(this); }

  ShortTime wall_panel_emulation_start_;
  WallPanelEmulationState wall_panel_emulation_state_{EMULATION_AT_BOOT};
  struct {
    uint8_t window_slots : 4;  // emulation slots until polls starts over
    uint8_t polls : 4;         // polls read that ratgdo did not send
  } late_panel_{};
};

}  // namespace esphome::ratgdo::secplus1

#endif  // PROTOCOL_SECPLUSV1
