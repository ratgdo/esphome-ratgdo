#pragma once

#ifdef PROTOCOL_SECPLUSV1

#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "ratgdo_state.h"
#include "secplus1_button.h"
#include "secplus_door.h"
#include "short_time.h"

#include <cstdint>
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

// The door command sequencing, door status and received command handling of Secplus1, split out so unit tests can build
// it against a fake host instead of ESPHome, as DoorControl is for RATGDOComponent. Host is the class that derives from
// this one (CRTP): Secplus1 on the device. The definitions are in secplus1_door_impl.h, compiled once in secplus1.cpp;
// the obstruction sources' are in secplus1_obstruction_impl.h, compiled once in door_control.cpp.
template<typename Host> class Secplus1Door : public SecplusSharedHooks {
 public:
  void door_action(DoorAction action);
  void set_light(bool on);
  void set_lock(bool locked);
  // Calls off the press not sent yet, a command that waits for the last press's answer, and the rest
  // of a sequence. Only a STOP already out keeps its second toggle (stop_if_moving())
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
  // state the opener reports answers it (door_status_received_()), which takes one poll:
  // every 200 to 750 ms, by wall panel
  static constexpr uint32_t PRESS_ANSWER_WAIT_MS = 2000;
  // The wall panel can ask for the door only every 750 ms, and a new state takes two reports that agree
  static constexpr uint32_t REPORT_WAIT_MS = 2000;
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
  // The beam is checked as the press goes out: door_press_ruled_out()
  template<typename Door> static constexpr bool own_stop_ruled_out(Door &) { return false; }
  // The STOP was a toggle already: no other press to try
  template<typename Door> static constexpr bool turn_after_unanswered_stop(Door &, DoorPending) { return false; }
  template<typename Door> static void encoder_step(Door &, int16_t) {}
  // The polls read the state again anyway
  template<typename Door> static void encoder_end_inferred(Door &, DoorState) {}
  // The hooks Security+ 1.0 and 2.0 answer alike: SecplusSharedHooks (secplus_door.h)
  // Security+ 1.0 shows OBSTRUCTED when the beam pin or the opener's fresh answer to the wall
  // panel's 0x39 poll says so, CLEAR when both clear (secplus1_obstruction_impl.h)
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

  void set_door_moving(bool moving);
  void set_door_state_expiry();
  void cancel_door_state_expiry();
  // Forgets the states and starts the search for a wall panel (secplus1_panel.h), for sync()
  void start_wall_panel_search();
  // A command from the transmit queue goes out
  void on_send(CommandType cmd, uint32_t now);
  // From loop()
  void timed_loop(uint32_t now) {
    this->light_presses_.loop(now);
    this->lock_presses_.loop(now);
    // The opener's answer ages out once its polls stop. Its age wraps in 16 bits only after 65 s
    if (this->flags_.obstruction_opener && this->obstruction_opener_ms_.age(now) >= OPENER_FRESH_MS) {
      this->drop_opener_obstruction();
    }
  }
  // The door press is the next byte to go out. True if the blocked beam rules it out (beam_rules_out()), however long
  // it waited: it has left the queue then
  bool door_press_ruled_out();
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
  // Calls off the door press waiting in the transmit queue, if there is one
  void remove_door_press_() {
    this->door_press_queued_ = false;
    this->host_()->remove_transmit_(CommandType::TOGGLE_DOOR_PRESS);
  }
  // One more press for a STOP. Just ahead of it goes a query of the door status, once the last press is released. If
  // the door has stopped or arrived since its last report, door_state_changed_() drops the press, but not with a
  // command behind the STOP: it goes out for that one. Without an answer it goes out too. The press is ratgdo's own:
  // with the beam blocked it is not sent to a door that opens, which can be at the top, unreported, where it would
  // close it. Not with a command behind the STOP: beam_rules_out() holds that back already, and door_state_changed_()
  // would drop the command if someone stops the door first
  void stop_again_();
  // One more press for action, for the last command or the next step of its sequence
  void toggle_door_(DoorAction action);
  // The door press goes out
  void door_press_sent_(uint32_t now);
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
    const DoorAction action = action_for(door.press_out_.direction() != DoorState::CLOSING);
    if (s == DoorState::UNKNOWN || door.went_wrong_way_(action, s)) {
      door.parent_()->door_action(action);  // through DoorControl: a Close has its closing delay
      door.correcting_ = true;
    }
  }
  // For on_door_state(): the STOP's press set the door moving. Some openers turn a closing door on a STOP, or the
  // door had reached its end, unreported. Stop it, unless it goes down for the Close behind the STOP
  static void stop_if_moving(Secplus1Door &door, DoorState s) {
    if (state_at_end(s)) {
      // Reported before the opener acted on the press: what the press does is still to come
      door.on_door_state(stop_if_moving);
      door.set_door_state_expiry();
      return;
    }
    const bool closes = s == DoorState::CLOSING;
    if (!state_moving(s) || (closes && door.parent_()->door_pending_ == DoorPending::CLOSE)) {
      return;
    }
    door.correcting_ |= closes;
    door.stop_again_();
    if (closes) {
      door.on_door_state(stop_if_still_closing);
      if (door.parent_()->door_pending_ == DoorPending::STOP) {
        // It can turn the door up again: a new command must not wait for it to stop
        door.parent_()->clear_pending_();
      }
    }
  }
  // For on_door_state(): the STOP's press changed nothing. The wall panel can garble it on the wire, or the release
  // before it, so a door that still closes gets one more. Not for the Close behind the STOP
  static void stop_if_still_closing(Secplus1Door &door, DoorState s) {
    if (s == DoorState::UNKNOWN && door.maybe_door_state_ == DoorState::CLOSING &&
        door.parent_()->door_pending_ != DoorPending::CLOSE) {
      door.stop_again_();
    }
  }
  // For on_door_state(): what a STOP's first press did, or its second one if that changed nothing
  static void check_stop(Secplus1Door &door, DoorState s) {
    stop_if_still_closing(door, s);
    if (door.door_press_queued_) {
      door.on_door_state(stop_if_moving);
    } else {
      stop_if_moving(door, s);  // nothing for UNKNOWN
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
  // Two polls in a row with the same reading confirm it; one is enough behind a 0x37 wall panel.
  // Keeps the reading in maybe for the next poll
  template<typename T> bool confirm_(T state, T &maybe);
  // The light's or lock's state in a poll's answer, published once it is confirmed and ratgdo's own
  // presses have settled. The first one after them is published as is, then two polls confirm again
  template<typename T> void button_status_(ButtonPresses &presses, T reported, T &maybe, T &state);

  // A poll with 0x37: notes that kind of panel; unless emulating, sends a lock press or asks for the status
  inline void ESPHOME_ALWAYS_INLINE poll_0x37_heard_();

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
  ShortTime last_status_query_;                // after a silent 0x37 panel, the wrap makes one query up to 10 s late
  ShortTime obstruction_opener_ms_;            // when the opener's last 0x39 answer came
  bool door_press_queued_{false};              // a door press is in the transmit queue, one at most
  bool replaces_open_{false};                  // the last command called off an Open before its press went out
  DoorAction press_for_{DoorAction::UNKNOWN};  // the command of the last press, queued or sent
  DoorAction waiting_{DoorAction::UNKNOWN};    // the command wait_for_answer_() holds back
  void (*next_)(Secplus1Door &, DoorState){nullptr};  // on_door_state()'s step, or none
  uint8_t own_byte_{0};  // the last byte sent, until its echo is read; every board reads its polls back
  // press_for_'s next presses are ratgdo's own: given up if someone else stops the door
  bool correcting_{false};
  bool to_position_{false};  // press_for_ is a move to a position
  bool move_seen_{false};    // a report showed the last move: moved_down_ is not a guess
  bool moved_down_{false};   // the last move was down: from STOPPED a press opens the door
  struct {
    bool door_moving : 1;
    bool is_0x37_panel : 1;
    bool obstruction_pin : 1;     // the beam pin's last reading was a break
    bool obstruction_opener : 1;  // the opener's last fresh 0x39 answer was OBSTRUCTED
  } flags_{};
  // The state confirmed by the opener's reports (for the light and lock, the one asked for until they
  // settle), and in maybe_ the last report
  DoorState door_state_{DoorState::UNKNOWN};
  DoorState maybe_door_state_{DoorState::UNKNOWN};
  LightState light_state_{LightState::UNKNOWN};
  LightState maybe_light_state_{LightState::UNKNOWN};
  LockState lock_state_{LockState::UNKNOWN};
  LockState maybe_lock_state_{LockState::UNKNOWN};
};

}  // namespace esphome::ratgdo::secplus1

#endif  // PROTOCOL_SECPLUSV1
