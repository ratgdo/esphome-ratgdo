#pragma once

#ifdef PROTOCOL_SECPLUSV1

#include "door_control.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "ratgdo_state.h"
#include "secplus_door.h"
#include "secplus_press.h"

#include <cstddef>
#include <cstdint>
#include <iterator>
#include <type_traits>
#include <utility>

namespace esphome::ratgdo::secplus1 {

ENUM_SPARSE(CommandType, uint8_t,
    (TOGGLE_DOOR_PRESS, 0x30),
    (TOGGLE_DOOR_RELEASE, 0x31),
    (TOGGLE_LIGHT_PRESS, 0x32),
    (TOGGLE_LIGHT_RELEASE, 0x33),
    (TOGGLE_LOCK_PRESS, 0x34),
    (TOGGLE_LOCK_RELEASE, 0x35),
    (QUERY_DOOR_STATUS_0x37, 0x37),
    (QUERY_DOOR_STATUS, 0x38),
    (OBSTRUCTION, 0x39),
    (QUERY_OTHER_STATUS, 0x3A),
    (UNKNOWN, 0xFF), )

struct RxCommand {
    CommandType req { CommandType::UNKNOWN };
    uint8_t resp { 0 };
};

enum class WallPanelEmulationState : uint8_t {
    WAITING,
    RUNNING,
    PANEL_SEEN, // until a restart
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
inline constexpr WallPanelEmulationState EMULATION_AT_BOOT = EMULATE_WALL_PANEL == EmulateWallPanel::NEVER ? WallPanelEmulationState::PANEL_SEEN : WallPanelEmulationState::WAITING;

// The bytes an emulated wall panel sends: a startup burst, then the polls from SECPLUS1_POLLS_START on, repeated
static const uint8_t secplus1_states[] PROGMEM = { 0x35, 0x35, 0x35, 0x35, 0x33, 0x33, 0x53, 0x53, 0x38, 0x3A, 0x3A, 0x3A, 0x39, 0x38, 0x3A, 0x38, 0x3A, 0x39 };
static constexpr size_t SECPLUS1_POLLS_START = 15;

// A wall panel can start polling after emulation began. This many polls that ratgdo did not send, within
// LATE_PANEL_WINDOW slots of 250 ms, end the emulation; a panel sends about 12 in that time
static constexpr uint8_t LATE_PANEL_POLLS = 5;
static constexpr uint8_t LATE_PANEL_WINDOW = 12;
static_assert(LATE_PANEL_POLLS < 16 && LATE_PANEL_WINDOW <= 16, "both are counted in 4 bits");

// Longer than the slowest doors take to travel (about 90 s): door_moving expires after it
// without a status showing the door at rest (#723)
static constexpr uint32_t DOOR_MOVING_TIMEOUT = 100000;

// The opener's light status can lag a light toggle and bounce on/off/on while it settles, so polled
// light status is ignored while a light press or its releases wait to go out, and this long after
// the last light byte goes out
static constexpr uint32_t LIGHT_SETTLE_TIMEOUT = 2000;

// Releases Secplus1Transmit::enqueue_command_pair() queues after a light press, this far apart (the
// first this long after the press)
static constexpr uint8_t LIGHT_RELEASES = 2;
static constexpr uint32_t LIGHT_RELEASE_SPACING = 250;
static_assert(LIGHT_RELEASES >= 1 && LIGHT_RELEASES <= 3, "LIGHT_RELEASES must fit light_.releases_due (2 bits)");

// A light press goes out no sooner than this after the last light byte, so after the previous press's
// last release (500 ms after it): the queue sends by due time, and a press ahead of those releases
// reads as one held press or gets the single release some openers revert
static constexpr uint32_t LIGHT_PRESS_SPACING = 750;
static_assert(LIGHT_PRESS_SPACING > LIGHT_RELEASES * LIGHT_RELEASE_SPACING, "a light press must follow the last release");

// The door press in the transmit queue, one at most (toggle_door()); one CANCELLED is dropped instead
// of sent
enum class DoorPress : uint8_t {
    NONE,
    QUEUED,
    CANCELLED,
};

// The door command sequencing, door status, received command and wall panel emulation handling
// of Secplus1, split out so unit tests can build it against a fake host instead of ESPHome, as
// DoorControl is for RATGDOComponent. Host is the class that derives from this one (CRTP):
// Secplus1 on the device. The door, light and lock states live in Host; the light settle, door
// press and wall panel state is here. The definitions are in secplus1_door_impl.h, compiled once in secplus1.cpp;
// the obstruction sources' are in secplus1_obstruction_impl.h, compiled once in door_control.cpp.
template <typename Host>
class Secplus1Door : public SecplusSharedHooks {
public:
    void door_action(DoorAction action);
    void light_action(LightAction action);
    void lock_action(LockAction action);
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
    // How long a press counts as unanswered. A moving door reports its state every 200 to 400 ms,
    // which leaves ample margin
    static constexpr uint32_t PRESS_ANSWER_WAIT_MS = 2000;
    // Past the STOP's answer window
    static constexpr uint32_t STOP_ANSWER_WAIT_MS = PRESS_ANSWER_WAIT_MS + 500;
    // Each press sent is answered by the next new state the opener reports (door_status_received())
    template <typename Door>
    static bool press_unanswered(Door& door)
    {
        const auto& press = door.protocol_.press_out_;
        return press.unanswered() && press.sent_within(millis(), PRESS_ANSWER_WAIT_MS);
    }
    // The unanswered press's direction, else the newest report, confirmed or not. With no report yet,
    // the state shown
    template <typename Door>
    static DoorState door_state_ahead(Door& door)
    {
        auto& protocol = door.protocol_;
        if (press_unanswered(door)) {
            return protocol.press_out_.direction();
        }
        return protocol.door_state == DoorState::UNKNOWN || protocol.door_state == protocol.maybe_door_state ? *door.door_state : protocol.maybe_door_state;
    }
    // The opener reports CLOSED at the closed limit: nothing to correct
    template <typename Door>
    static DoorState door_state_received(Door& door, DoorState reported, bool from_opener)
    {
        if (from_opener) {
            encoder_direction_reported(door, reported);
        }
        return reported;
    }
    template <typename Door>
    static void restored_at_boot(Door&, bool) { }
    // The beam is checked as the press goes out: press_allowed_()
    template <typename Door>
    static constexpr bool own_stop_ruled_out(Door&) { return false; }
    // door_press_due() makes no toggle of a STOP at rest
    template <typename Door>
    static constexpr bool stop_starts_door(Door&) { return false; }
    // The STOP was a toggle already: no other press to try
    template <typename Door>
    static constexpr bool turn_after_unanswered_stop(Door&, DoorPending) { return false; }
    template <typename Door>
    static void encoder_step(Door&, int16_t) { }
    // The polls read the state again anyway
    template <typename Door>
    static void encoder_end_inferred(Door&, DoorState) { }
    // The encoder direction the opener's reports teach (door_state_changing(), secplus_door.h) is
    // not saved
    template <typename Door>
    static void encoder_direction_learned(Door&, bool) { }
    // The hooks Security+ 1.0 and 2.0 answer alike: SecplusSharedHooks (secplus_door.h)
    // Security+ 1.0 shows OBSTRUCTED when the beam pin or the opener's fresh answer to the wall
    // panel's 0x39 poll says so, CLEAR when both clear (secplus1_obstruction_impl.h)
    // The opener's answer ages out once its polls stop
    template <typename Door>
    static inline void ESPHOME_ALWAYS_INLINE obstruction_checked(Door& door, uint32_t now)
    {
        // Its age wraps in 16 bits after 65 s; checked every OBSTRUCTION_CHECK_PERIOD, long before
        if (door.flags_.obstruction_opener && static_cast<uint16_t>(now - door.obstruction_opener_ms_) >= OPENER_FRESH_MS) {
            drop_opener_obstruction(door);
        }
    }
    template <typename Door>
    static inline ObstructionState ESPHOME_ALWAYS_INLINE pin_obstruction_state(Door& door, bool obstructed);

    // How long the opener's OBSTRUCTED answer counts once its polls stop: polls come every 750 ms,
    // and a queued byte holding one off renews it (poll_slot_taken())
    static constexpr uint16_t OPENER_FRESH_MS = 2000;
    // The opener's answer to the 0x39 poll, asked every poll cycle
    template <typename Door>
    static void opener_obstruction(Door& door, ObstructionState obstruction_state);
    // The polls that renew the opener's answer stopped (a sync, or a 0x37 panel took over): forget it
    template <typename Door>
    static void drop_opener_obstruction(Door& door);
    // The emulated panel sent a queued byte in a poll's place, so the polls come a slot later: what
    // waits behind a STOP waits from this slot for the polls that confirm its answer, and the
    // opener's 0x39 answer stays fresh until its poll goes out
    template <typename Door>
    static void poll_slot_taken(Door& door);

    bool emulating() { return EMULATE_WALL_PANEL != EmulateWallPanel::NEVER && this->host_()->wall_panel_emulation_state_ == WallPanelEmulationState::RUNNING; }
    void set_door_moving(bool moving);
    void set_door_state_expiry();
    void cancel_door_state_expiry();
    // Restart the wall panel search sync() runs after boot: emulation starts if no panel shows up
    void start_wall_panel_search();
    // A command from the transmit queue goes out: after a light byte, hold off the light status until
    // LIGHT_SETTLE_TIMEOUT after the last of its releases
    void on_send(CommandType cmd);
    // cmd, at the front of the queue, is a cancelled light or door press: true, and it counts as gone.
    // So is a door press the blocked beam rules out (press_allowed_()), however long it waited there
    bool take_cancelled(CommandType cmd);
    // Every byte ratgdo sends goes out here, so its echo is known as its own
    void send_byte(uint8_t byte)
    {
        this->own_byte_ = byte;
        this->host_()->transmit_byte(byte);
    }
    // From loop(): ends the light byte timing once its settle window has passed
    void light_loop()
    {
        if (this->light_.timing && millis() - this->light_command_at_ >= LIGHT_SETTLE_TIMEOUT) {
            this->light_.timing = false;
        }
    }

    // Run next once, on the next new state after the press queued or already out, or with UNKNOWN if
    // none comes within PRESS_ANSWER_WAIT_MS. next may queue another press and register what follows it
    void on_door_state(void (*next)(Secplus1Door&, DoorState));

protected:
    // What the beam pin and the opener's answer say together
    template <typename Door>
    static ObstructionState obstruction_shown_(Door& door);
    // Once the pin is detected, show obstruction_shown_()
    template <typename Door>
    static void publish_obstruction_sources_(Door& door);
    // One more press for action, for the last command or the next step of its sequence
    void toggle_door(DoorAction action);
    // The door press goes out
    void door_press_sent_();
    void press_ignored_();
    void time_command_(bool pressed);
    void give_up_press_();
    // For on_door_state(): the next toggle of a sequence that has just stopped the door
    static void toggle_if_stopped_(Secplus1Door& door, DoorState s)
    {
        if (s == DoorState::STOPPED) {
            door.correcting_ = true;
            door.toggle_door(door.press_for_);
        }
    }
    // Asked as a press is about to go out. With the beam blocked the door may open, and the user may stop
    // it, but no press may close it, or stop it on its way up as a step of another command
    inline bool ESPHOME_ALWAYS_INLINE press_allowed_();
    // The press sent for action moved the door the other way. From the end opposite to the one asked for
    // it can only have turned around by itself
    bool went_wrong_way_(DoorAction action, DoorState s) const
    {
        const bool opens = action == DoorAction::OPEN;
        const DoorState other_end = opens ? DoorState::CLOSED : DoorState::OPEN;
        return this->press_out_.before() != other_end && (s == other_end || s == (opens ? DoorState::CLOSING : DoorState::OPENING));
    }
    // For on_door_state(): what a press from STOPPED did. A door that goes the other way is stopped,
    // which turns it on some openers, and sent back
    static void turn_if_wrong_way_(Secplus1Door& door, DoorState s)
    {
        if (door.went_wrong_way_(door.press_for_, s)) {
            door.correcting_ = true;
            door.toggle_door(door.press_for_);
            door.on_door_state(toggle_if_stopped_);
        }
    }
    // For on_door_state(): a command took no press, as the press already out was to send the door its
    // way. Send it if no report came (the opener ignored that press), or if a stopped door goes the
    // other way (a move from the wall was missed). From OPEN or CLOSED it can only have turned around
    static void send_if_wrong_way_(Secplus1Door& door, DoorState s)
    {
        const DoorAction action = door.press_out_.direction() == DoorState::CLOSING ? DoorAction::CLOSE : DoorAction::OPEN;
        if (s == DoorState::UNKNOWN || door.went_wrong_way_(action, s)) {
            door.parent_()->door_action(action); // through DoorControl: a Close has its closing delay
            door.correcting_ = true;
        }
    }
    // For on_door_state(): some openers turn a closing door on a STOP, and take another toggle to stop
    static void stop_if_opening_(Secplus1Door& door, DoorState s)
    {
        if (s == DoorState::OPENING) {
            door.toggle_door(DoorAction::STOP);
        }
    }
    // Run action once a report answers the press that is out, or none can any more
    void wait_for_answer_(DoorAction action);
    // The door reported s, or UNKNOWN for no answer: the sequence's next step, then the waiting command
    void __attribute__((noinline)) run_waiting_(DoorState s);
    DoorAction stop_waiting_(); // returns it, or UNKNOWN for none
    // A QUERY_DOOR_STATUS response from the opener
    void door_status_received(uint8_t resp);
    // A command read from the bus, sent by the opener or the wall panel
    void handle_command(const RxCommand& cmd);
    void wall_panel_emulation(size_t index = 0);
    // A light press waits to go out (not one cancelled), its releases wait, or its settle window is
    // open: light_state is the state asked for
    bool light_settling();
    // Two polls in a row with the same reading confirm it; one is enough behind a 0x37 wall panel,
    // or with force. Keeps the reading in maybe for the next poll
    template <typename T>
    bool confirm_(T state, T& maybe, bool force);

    void panel_poll_heard_();
    // There is a wall panel: ratgdo does not emulate one until it restarts
    void panel_seen_();

    Host* host_() { return static_cast<Host*>(this); }
    // The RATGDOComponent the protocol reports to (RATGDOComponent itself in the tests' harness)
    auto* parent_() { return this->host_()->ratgdo_; }

    uint32_t light_command_at_ { 0 }; // when the last light byte went out, while light_.timing
    struct {
        uint8_t press_queued : 1; // a light press waits in the transmit queue
        uint8_t press_cancelled : 1; // that press is dropped instead of sent
        uint8_t press_echo : 1; // ESP32: a light press went out and its echo is not read yet
        // A light byte went out at light_command_at_, and no status after its settle window is
        // published yet (a flag, as every millis() value, 0 too, is a valid time)
        uint8_t byte_sent : 1;
        uint8_t releases_due : 2; // releases of the last light press not sent yet
        // light_command_at_ is within LIGHT_SETTLE_TIMEOUT; loop() clears it after, so the time
        // since cannot wrap back into the spacing or settle window ~49.7 days later
        uint8_t timing : 1;
    } light_ { };
    // Three of one byte, which fill the padding after light_
    DoorPress door_press_ { DoorPress::NONE };
    DoorAction press_for_ { DoorAction::UNKNOWN }; // the command of the last press, queued or sent
    DoorAction waiting_ { DoorAction::UNKNOWN }; // the command wait_for_answer_() holds back
    void (*next_)(Secplus1Door&, DoorState) { nullptr }; // on_door_state()'s step, or none
    DoorPressSent press_out_ { }; // the last door press sent, until a report answers it
    uint8_t own_byte_ { 0 }; // the last byte sent, until its echo is read; every board reads its polls back
    struct {
        uint8_t window_slots : 4; // emulation slots until polls starts over
        uint8_t polls : 4; // polls read that ratgdo did not send
    } late_panel_ { };
    // press_for_'s next presses are ratgdo's own: given up if someone else stops the door
    bool correcting_ { false };
    bool to_position_ { false }; // press_for_ is a move to a position
    bool move_seen_ { false }; // a report showed the last move: moved_down_ is not a guess
    bool moved_down_ { false }; // the last move was down: from STOPPED a press opens the door
};

} // namespace esphome::ratgdo::secplus1

#endif // PROTOCOL_SECPLUSV1
