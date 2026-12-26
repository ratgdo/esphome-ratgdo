#pragma once

#ifdef PROTOCOL_SECPLUSV1

#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "ratgdo_state.h"
#include "secplus1_button.h"
#include "secplus_door.h"
#include "short_time.h"

#include <cstddef>
#include <cstdint>
#include <iterator>
#include <type_traits>
#include <utility>

namespace esphome::ratgdo {
class RATGDOComponent;
}

namespace esphome::ratgdo::secplus1 {

// clang-format off: one value per line
ENUM_SPARSE(CommandType, uint8_t,
  (TOGGLE_DOOR_PRESS, 0x30),
  (TOGGLE_DOOR_RELEASE, 0x31),
  (TOGGLE_LIGHT_PRESS, 0x32),
  (TOGGLE_LIGHT_RELEASE, 0x33),
  (TOGGLE_LOCK_PRESS, 0x34),
  (TOGGLE_LOCK_RELEASE, 0x35),
  (QUERY_DOOR_STATUS_0x37, 0x37),  // NOLINT(readability-identifier-naming): the byte, written as everywhere else
  (QUERY_DOOR_STATUS, 0x38),
  (OBSTRUCTION, 0x39),
  (QUERY_OTHER_STATUS, 0x3A),
  (UNKNOWN, 0xFF), )
// clang-format on

// A press is even, and its release the next number
inline constexpr bool is_release(CommandType cmd) { return static_cast<uint8_t>(cmd) & 1; }

// A byte that asks the opener for its state, from a wall panel or ratgdo
inline constexpr bool is_poll(uint8_t byte) {
  return byte >= static_cast<uint8_t>(CommandType::QUERY_DOOR_STATUS_0x37) &&
         byte <= static_cast<uint8_t>(CommandType::QUERY_OTHER_STATUS);
}

// The range read_command_() takes as the first byte of a packet
static constexpr uint8_t FIRST_COMMAND_BYTE = static_cast<uint8_t>(CommandType::TOGGLE_DOOR_PRESS);
static constexpr uint8_t LAST_COMMAND_BYTE = static_cast<uint8_t>(CommandType::QUERY_OTHER_STATUS);

// Bits of the opener's answer to QUERY_OTHER_STATUS
static constexpr uint8_t OTHER_STATUS_LIGHT_ON = 0x04;
static constexpr uint8_t OTHER_STATUS_UNLOCKED = 0x08;

struct RxCommand {
  CommandType req{CommandType::UNKNOWN};
  uint8_t resp{0};
};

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

// Longer than the slowest doors take to travel (about 90 s): door_moving expires after it
// without a status showing the door at rest (#723)
static constexpr uint32_t DOOR_MOVING_TIMEOUT = 100000;

// With a panel that polls with 0x37, ratgdo asks for the door status this often while the door is at rest
static constexpr uint32_t STATUS_QUERY_INTERVAL_MS = 10000;

// Releases Secplus1Transmit::enqueue_command_pair_() queues after a light press, this far apart (the
// first this long after the press)
static constexpr uint8_t LIGHT_RELEASES = 2;
static constexpr uint32_t LIGHT_RELEASE_SPACING = 250;
static_assert(LIGHT_RELEASES >= 1, "ButtonPresses::byte_sent() takes 0 for a release");
// And after a lock press
static constexpr uint8_t LOCK_RELEASES = 1;

// A light press goes out no sooner than this after the last light byte, so after the previous press's
// last release (500 ms after it): the queue sends by due time, and a press ahead of those releases
// reads as one held press or gets the single release some openers revert
static constexpr uint32_t LIGHT_PRESS_SPACING = 750;
static_assert(LIGHT_PRESS_SPACING > LIGHT_RELEASES * LIGHT_RELEASE_SPACING,
              "a light press must follow the last release");

// The door command sequencing, door status, received command and wall panel emulation handling
// of Secplus1, split out so unit tests can build it against a fake host instead of ESPHome, as
// DoorControl is for RATGDOComponent. Host is the class that derives from this one (CRTP):
// Secplus1 on the device. The definitions are in secplus1_door_impl.h, compiled once in secplus1.cpp;
// the obstruction sources' are in secplus1_obstruction_impl.h, compiled once in door_control.cpp.
template<typename Host> class Secplus1Door : public SecplusSharedHooks {
 public:
  void door_action(DoorAction action);
  void set_light(bool on);
  void set_lock(bool locked);
  // Calls off the press not sent yet, a command that waits for the last press's answer, and the rest
  // of a sequence. Only a STOP already out keeps its second toggle, whatever waits behind it
  DoorAction cancel_queued_door_commands();
  void drop_sequence();

  // DoorControl hooks. DoorProtocolContract (door_protocol.h) says what each one asks; the comments
  // here say why this protocol's answer differs
  // The door is at rest or goes the way asked, as far as is known: a press still out shows it
  void door_press_skipped();
  // door_action() works out a Close's toggles itself
  static constexpr bool closes_without_sensors() { return true; }
  static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
  // How long a press counts as unanswered (press_unanswered(), secplus_door.h): the next new
  // state the opener reports answers it (door_status_received_()). A moving door reports its state
  // every 200 to 400 ms, which leaves ample margin
  static constexpr uint32_t PRESS_ANSWER_WAIT_MS = 2000;
  // Past the STOP's answer window
  static constexpr uint32_t STOP_ANSWER_WAIT_MS = PRESS_ANSWER_WAIT_MS + 500;
  // The unanswered press's direction, else the newest report, confirmed or not. With no report yet,
  // the state shown
  template<typename Door> static DoorState door_state_ahead(Door &door) {
    auto &protocol = door.protocol_;
    if (press_unanswered(door)) {
      return protocol.press_out_.direction();
    }
    return protocol.door_state_ == DoorState::UNKNOWN || protocol.door_state_ == protocol.maybe_door_state_
               ? *door.door_state
               : protocol.maybe_door_state_;
  }
  // The opener reports CLOSED at the closed limit: nothing to correct
  template<typename Door> static DoorState door_state_received(Door &door, DoorState reported, bool from_opener) {
    if (from_opener) {
      encoder_direction_reported(door, reported);
    }
    return reported;
  }
  template<typename Door> static void restored_at_boot(Door &, bool) {}
  // The beam is checked as the press goes out: press_ruled_out_()
  template<typename Door> static constexpr bool own_stop_ruled_out(Door &) { return false; }
  // The STOP was a toggle already: no other press to try
  template<typename Door> static constexpr bool turn_after_unanswered_stop(Door &, DoorPending) { return false; }
  template<typename Door> static void encoder_step(Door &, int16_t) {}
  // The polls read the state again anyway
  template<typename Door> static void encoder_end_inferred(Door &, DoorState) {}
  // The encoder direction the opener's reports teach (door_state_changing(), secplus_encoder.h) is
  // not saved
  template<typename Door> static void encoder_direction_learned(Door &, bool) {}
  // The hooks Security+ 1.0 and 2.0 answer alike: SecplusSharedHooks (secplus_door.h)
  // Security+ 1.0 shows OBSTRUCTED when the beam pin or the opener's fresh answer to the wall
  // panel's 0x39 poll says so, CLEAR when both clear (secplus1_obstruction_impl.h)
  // The opener's answer ages out once its polls stop
  template<typename Door> static inline void ESPHOME_ALWAYS_INLINE obstruction_checked(Door &door, uint32_t now) {
    // Its age wraps in 16 bits after 65 s; checked every OBSTRUCTION_CHECK_PERIOD, long before
    auto &protocol = door.protocol_;
    if (protocol.flags_.obstruction_opener && protocol.obstruction_opener_ms_.age(now) >= OPENER_FRESH_MS) {
      protocol.drop_opener_obstruction();
    }
  }
  template<typename Door>
  static inline ObstructionState ESPHOME_ALWAYS_INLINE pin_obstruction_state(Door &door, bool obstructed);

  // How long the opener's OBSTRUCTED answer counts once its polls stop: polls come every 750 ms,
  // and a queued byte holding one off renews it (poll_slot_taken())
  static constexpr uint16_t OPENER_FRESH_MS = 2000;
  // The opener's answer to the 0x39 poll, asked every poll cycle
  void opener_obstruction(ObstructionState obstruction_state);
  // The polls that renew the opener's answer stopped (a sync, or a 0x37 panel took over): forget it
  void drop_opener_obstruction();
  // The emulated panel sent a queued byte in a poll's place, so the polls come a slot later: what
  // waits behind a STOP waits from this slot for the polls that confirm its answer, and the
  // opener's 0x39 answer stays fresh until its poll goes out
  void poll_slot_taken();

  bool emulating() {
    return EMULATE_WALL_PANEL != EmulateWallPanel::NEVER &&
           this->wall_panel_emulation_state_ == WallPanelEmulationState::RUNNING;
  }
  void set_door_moving(bool moving);
  void set_door_state_expiry();
  void cancel_door_state_expiry();
  // Restart the wall panel search sync() runs after boot: emulation starts if no panel shows up
  void start_wall_panel_search();
  // A command from the transmit queue goes out
  void on_send(CommandType cmd);
  // From loop()
  void button_loop() {
    const uint32_t now = millis();
    this->light_presses_.loop(now);
    this->lock_presses_.loop(now);
  }
  // The door press is the next byte to go out. True if the blocked beam rules it out (press_ruled_out_()), however
  // long it waited: it is called off
  bool door_press_ruled_out() {
    if (!this->press_ruled_out_()) {
      return false;
    }
    this->give_up_press_();
    return true;
  }
  // Every byte ratgdo sends goes out here, so its echo is known as its own
  void send_byte(uint8_t byte) {
    this->own_byte_ = byte;
    this->host_()->transmit_byte_(byte);
  }

  // Run next once, on the next new state after the press queued or already out, or with UNKNOWN if
  // none comes within PRESS_ANSWER_WAIT_MS. next may queue another press and register what follows it
  void on_door_state(void (*next)(Secplus1Door &, DoorState));

 protected:
  // What the beam pin and the opener's answer say together
  ObstructionState obstruction_shown_() const;
  // Once the pin is detected, show obstruction_shown_()
  void publish_obstruction_sources_();
  // Stores the state asked for, unless the state is unknown. True if that takes a press in the transmit queue; one
  // still there is called off instead
  template<typename T> bool ask_button_(ButtonPresses &presses, T &state, T asked, CommandType press) {
    if (state == asked || state == T::UNKNOWN) {
      return false;
    }
    state = asked;
    if (presses.ask()) {
      return true;
    }
    this->host_()->remove_transmit_(press);
    return false;
  }
  // The door press waiting in the transmit queue is called off
  void remove_door_press_() {
    this->door_press_queued_ = false;
    this->replaces_open_ = this->press_for_ == DoorAction::OPEN;
    this->host_()->remove_transmit_(CommandType::TOGGLE_DOOR_PRESS);
  }
  // One more press for action, for the last command or the next step of its sequence
  void toggle_door_(DoorAction action);
  // The door press goes out
  void door_press_sent_();
  void press_ignored_();
  void time_command_(bool pressed);
  void give_up_press_();
  // For on_door_state(): the next toggle of a sequence that has just stopped the door
  static void toggle_if_stopped(Secplus1Door &door, DoorState s) {
    if (s == DoorState::STOPPED) {
      door.correcting_ = true;
      door.toggle_door_(door.press_for_);
    }
  }
  // Whether the blocked beam rules out the press about to go out (beam_rules_out())
  inline bool ESPHOME_ALWAYS_INLINE press_ruled_out_();
  // The press sent for action moved the door the other way. From the end opposite to the one asked for
  // it can only have turned around by itself
  bool went_wrong_way_(DoorAction action, DoorState s) const {
    const bool opens = action == DoorAction::OPEN;
    const DoorState other_end = end_for(!opens);
    return this->press_out_.before() != other_end && (s == other_end || s == way_for(!opens));
  }
  // For on_door_state(): what a press from STOPPED did. A door that goes the other way is stopped,
  // which turns it on some openers, and sent back
  static void turn_if_wrong_way(Secplus1Door &door, DoorState s) {
    if (door.went_wrong_way_(door.press_for_, s)) {
      door.correcting_ = true;
      door.toggle_door_(door.press_for_);
      door.on_door_state(toggle_if_stopped);
    }
  }
  // For on_door_state(): a command took no press, as the press already out was to send the door its
  // way. Send it if no report came (the opener ignored that press), or if a stopped door goes the
  // other way (a move from the wall was missed). From OPEN or CLOSED it can only have turned around
  static void send_if_wrong_way(Secplus1Door &door, DoorState s) {
    const DoorAction action = door.press_out_.direction() == DoorState::CLOSING ? DoorAction::CLOSE : DoorAction::OPEN;
    if (s == DoorState::UNKNOWN || door.went_wrong_way_(action, s)) {
      door.parent_()->door_action(action);  // through DoorControl: a Close has its closing delay
      door.correcting_ = true;
    }
  }
  // For on_door_state(): some openers turn a closing door on a STOP, and take another toggle to stop
  static void stop_if_opening(Secplus1Door &door, DoorState s) {
    if (s == DoorState::OPENING) {
      door.toggle_door_(DoorAction::STOP);
    }
  }
  // Run action once a report answers the press that is out, or none can any more
  void wait_for_answer_(DoorAction action);
  // The door reported s, or UNKNOWN for no answer: the sequence's next step, then the waiting command
  void __attribute__((noinline)) run_waiting_(DoorState s);
  DoorAction stop_waiting_();  // returns it, or UNKNOWN for none
  // A QUERY_DOOR_STATUS response from the opener
  void door_status_received_(uint8_t resp);
  // The door state reported differs from the last report's, confirmed or not
  inline void ESPHOME_ALWAYS_INLINE door_state_changed_(DoorState door_state);
  // The door state reported is confirmed, changed or not
  inline void ESPHOME_ALWAYS_INLINE door_state_confirmed_(DoorState door_state);
  // In a move to a position the door is confirmed to move; before: the state confirmed last. After received(),
  // which can end the move's timer: this may start it again
  inline void ESPHOME_ALWAYS_INLINE position_move_reported_(DoorState door_state, DoorState before);
  // A command read from the bus, sent by the opener or the wall panel
  void handle_command_(const RxCommand &cmd);
  void wall_panel_emulation_(size_t index = 0);
  // Two polls in a row with the same reading confirm it; one is enough behind a 0x37 wall panel.
  // Keeps the reading in maybe for the next poll
  template<typename T> bool confirm_(T state, T &maybe);
  // The light's or lock's state in a poll's answer, published once it is confirmed and ratgdo's own
  // presses have settled. The first one after them is published as is, then two polls confirm again
  template<typename T> void button_status_(ButtonPresses &presses, T reported, T &maybe, T &state);

  // A poll with 0x37: notes that kind of panel; unless emulating, sends a lock press or asks for the status
  inline void ESPHOME_ALWAYS_INLINE poll_0x37_heard_();
  void panel_poll_heard_();
  // There is a wall panel: ratgdo does not emulate one until it restarts
  void panel_seen_();

  Host *host_() { return static_cast<Host *>(this); }
  // The hub the protocol reports to. auto: its members are looked up only where it is complete
  auto *parent_() { return this->ratgdo_; }

  // The light's or lock's presses, for one of their bytes in the transmit queue; else nullptr
  ButtonPresses *presses_for_(CommandType cmd) {
    // A press and its release differ in the lowest bit only
    const uint8_t pair = static_cast<uint8_t>(cmd) >> 1;
    if (pair == static_cast<uint8_t>(CommandType::TOGGLE_LIGHT_PRESS) >> 1) {
      return &this->light_presses_;
    }
    return pair == static_cast<uint8_t>(CommandType::TOGGLE_LOCK_PRESS) >> 1 ? &this->lock_presses_ : nullptr;
  }

  RATGDOComponent *ratgdo_;  // first: the closer to the start, the shorter the code that reads it
  ButtonPresses light_presses_{};
  ButtonPresses lock_presses_{};
  ShortTime wall_panel_emulation_start_;
  ShortTime last_status_query_;                // after a silent 0x37 panel, the wrap makes one query up to 10 s late
  bool door_press_queued_{false};              // a door press is in the transmit queue, one at most
  bool replaces_open_{false};                  // the last command called off an Open before its press went out
  DoorAction press_for_{DoorAction::UNKNOWN};  // the command of the last press, queued or sent
  DoorAction waiting_{DoorAction::UNKNOWN};    // the command wait_for_answer_() holds back
  void (*next_)(Secplus1Door &, DoorState){nullptr};  // on_door_state()'s step, or none
  uint8_t own_byte_{0};  // the last byte sent, until its echo is read; every board reads its polls back
  struct {
    uint8_t window_slots : 4;  // emulation slots until polls starts over
    uint8_t polls : 4;         // polls read that ratgdo did not send
  } late_panel_{};
  // press_for_'s next presses are ratgdo's own: given up if someone else stops the door
  bool correcting_{false};
  bool to_position_{false};  // press_for_ is a move to a position
  bool move_seen_{false};    // a report showed the last move: moved_down_ is not a guess
  bool moved_down_{false};   // the last move was down: from STOPPED a press opens the door
  // The state confirmed by the opener's reports (for the light and lock, the one asked for until they
  // settle), and in maybe_ the last report
  DoorState door_state_{DoorState::UNKNOWN};
  DoorState maybe_door_state_{DoorState::UNKNOWN};
  LightState light_state_{LightState::UNKNOWN};
  LightState maybe_light_state_{LightState::UNKNOWN};
  LockState lock_state_{LockState::UNKNOWN};
  LockState maybe_lock_state_{LockState::UNKNOWN};
  WallPanelEmulationState wall_panel_emulation_state_{EMULATION_AT_BOOT};
  struct {
    bool door_moving : 1;
    bool is_0x37_panel : 1;
    bool obstruction_pin : 1;     // the beam pin's last reading was a break
    bool obstruction_opener : 1;  // the opener's last fresh 0x39 answer was OBSTRUCTED
  } flags_{};
  ShortTime obstruction_opener_ms_;  // when the opener's last 0x39 answer came
};

}  // namespace esphome::ratgdo::secplus1

#endif  // PROTOCOL_SECPLUSV1
