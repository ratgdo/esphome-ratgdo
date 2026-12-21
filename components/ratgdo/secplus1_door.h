#pragma once

#ifdef PROTOCOL_SECPLUSV1

#include "door_control.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "ratgdo_state.h"
#include "secplus_door.h"

#include <cstddef>
#include <cstdint>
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
    CommandType req;
    uint8_t resp;

    RxCommand()
        : req(CommandType::UNKNOWN)
        , resp(0)
    {
    }
    RxCommand(CommandType req_)
        : req(req_)
        , resp(0)
    {
    }
    RxCommand(CommandType req_, uint8_t resp_ = 0)
        : req(req_)
        , resp(resp_)
    {
    }
};

enum class WallPanelEmulationState : uint8_t {
    WAITING,
    RUNNING,
};

// The bytes an emulated wall panel sends: a startup burst, then the polls from index 15 on, repeated
static const uint8_t secplus1_states[] PROGMEM = { 0x35, 0x35, 0x35, 0x35, 0x33, 0x33, 0x53, 0x53, 0x38, 0x3A, 0x3A, 0x3A, 0x39, 0x38, 0x3A, 0x38, 0x3A, 0x39, 0x3A };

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

// The door command sequencing, door status, received command and wall panel emulation handling
// of Secplus1, split out so unit tests can build it against a fake host instead of ESPHome, as
// DoorControl is for RATGDOComponent. Host is the class that derives from this one (CRTP):
// Secplus1 on the device. The state still lives in Host, apart from the light settle state. The definitions are in secplus1_door_impl.h, compiled once in secplus1.cpp;
// the obstruction sources' are in secplus1_obstruction_impl.h, compiled once in ratgdo.cpp.
template <typename Host>
class Secplus1Door : public SecplusSharedHooks {
public:
    void door_action(DoorAction action);
    void light_action(LightAction action);
    // DoorControl calls off a door command not yet sent; none waits here (a toggle sequence is dropped
    // where it is stale)
    DoorAction cancel_queued_door_commands() { return DoorAction::UNKNOWN; }
    void drop_sequence();

    // DoorControl hooks: what DoorControl's shared code asks the protocol (door_control.h)
    // A press that sends nothing: drop a toggle sequence still under way
    void door_press_skipped() { this->drop_sequence(); }
    // No OPEN or CLOSE input of its own: every press is a toggle byte
    static constexpr bool has_output_for(DoorAction) { return false; }
    // A Close goes out as close_action_() picks it, CLOSE or the TOGGLE fallback
    static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
    // Nothing reports a press as it goes out: DoorControl takes it as sent once queued
    static constexpr bool REPORTS_PRESS_SENT = false;
    // The wait behind a STOP starts when DoorControl queues what waits (the STOP went out first)
    static constexpr bool STOP_WAIT_FROM_SEND = false;
    // The opener reports a door that stopped mid-travel
    static constexpr bool REPORTS_STOPS = true;
    // The opener reports CLOSED at the closed limit: no mark of whether the door left it
    static constexpr bool CLOSED_MARK = false;
    // No press is matched to the report that answers it: DoorControl acts on the reported state
    template <typename Door>
    static constexpr bool press_unanswered(Door&) { return false; }
    template <typename Door>
    static DoorState door_state_ahead(Door& door) { return *door.door_state; }
    template <typename Door>
    static void door_state_received(Door&, DoorState, bool) { }
    // Nothing to read back after an end only the encoder shows
    template <typename Door>
    static void encoder_end_inferred(Door&, DoorState) { }
    // No dry contact multi-press planning: DoorControl sends the command, and nothing is run again
    template <typename Door>
    static constexpr bool multi_press(Door&, DoorAction, DoorAction) { return false; }
    template <typename Door>
    static void cancel_rerun(Door&) { }
    template <typename Door>
    static constexpr bool move_press_reverses(Door&, float, float) { return false; }
    template <typename Door>
    static constexpr bool stop_press_reversed(Door&, DoorState, DoorPending) { return false; }
    // Nothing of dry contact's: the opener reports its stops, and there is no press direction to
    // keep for the encoder
    template <typename Door>
    static constexpr bool stop_wait_on_encoder(Door&, uint32_t&) { return false; }
    template <typename Door>
    static void press_called_off_moving(Door&) { }
    template <typename Door>
    static constexpr bool close_after_stop(Door&) { return false; }
    template <typename Door>
    static void encoder_move_started(Door&) { }
    template <typename Door>
    static void encoder_stopped(Door&) { }
    // The encoder direction the opener's reports teach (LEARNS_ENCODER_DIRECTION, secplus_door.h) is
    // not saved, and no closed end is read from the count
    template <typename Door>
    static void encoder_direction_learned(Door&, bool) { }
    template <typename Door>
    static bool encoder_direction_known(Door&) { return false; }
    template <typename Door>
    static void encoder_direction_loaded(Door&, uint8_t) { }
    template <typename Door>
    static bool encoder_off_the_bottom(Door&) { return false; }
    // The encoder and Toggle hooks Security+ 1.0 and 2.0 share: SecplusSharedHooks (secplus_door.h)
    // Security+ 1.0 shows OBSTRUCTED when the beam pin or the opener's fresh answer to the wall
    // panel's 0x39 poll says so, CLEAR when both clear (secplus1_obstruction_impl.h)
    // On every obstruction check, a pin reading or not: the opener's answer ages out
    template <typename Door>
    static inline void ESPHOME_ALWAYS_INLINE obstruction_checked(Door& door, uint32_t now);
    // A pin reading: what it and the opener's answer say together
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

    void set_door_moving(bool moving);
    void set_door_state_expiry();
    void cancel_door_state_expiry();
    // Restart the wall panel search sync() runs after boot: emulation starts if no panel shows up
    void start_wall_panel_search();
    // A command from the transmit queue is about to go out: after a light byte, hold off the light
    // status until LIGHT_SETTLE_TIMEOUT after the last of its releases. False for a cancelled light
    // press, which is dropped instead
    bool on_send(CommandType cmd);
    // on_send() drops cmd instead of sending it: a cancelled light press
    bool send_cancelled(CommandType cmd) { return cmd == CommandType::TOGGLE_LIGHT_PRESS && this->light_.press_cancelled; }
    // From loop(): ends the light byte timing once its settle window has passed
    void light_loop()
    {
        if (this->light_.timing && millis() - this->light_command_at_ >= LIGHT_SETTLE_TIMEOUT) {
            this->light_.timing = false;
        }
    }

    // Register a one-shot door state callback with automatic expiry. Opening from STOPPED chains
    // two: the first (wait for CLOSING) toggles and registers the second (wait for STOPPED), whose
    // expiry replaces the first's (same timeout ID). The callback runs before the expiry check so
    // that a callback which registers the next one keeps its expiry; it is only cancelled when
    // nothing new was queued.
    template <typename F>
    void on_door_state(F&& callback)
    {
        using Cb = std::decay_t<F>;
        this->host_()->on_door_state_([this, cb = Cb(std::forward<F>(callback))](DoorState s) {
            cb(s);
            if (!this->host_()->on_door_state_.count()) {
                this->cancel_door_state_expiry();
            }
        });
        this->set_door_state_expiry();
    }

protected:
    template <typename Door>
    static void age_opener_obstruction_(Door& door, uint32_t now);
    // What the beam pin and the opener's answer say together
    template <typename Door>
    static ObstructionState obstruction_shown_(Door& door);
    // Once the pin is detected, show obstruction_shown_()
    template <typename Door>
    static void publish_obstruction_sources_(Door& door);
    void toggle_door();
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
};

} // namespace esphome::ratgdo::secplus1

#endif // PROTOCOL_SECPLUSV1
