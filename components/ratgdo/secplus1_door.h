#pragma once

#ifdef PROTOCOL_SECPLUSV1

#include "esphome/core/hal.h"
#include "ratgdo_state.h"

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
// light status is ignored while a light press is queued and this long after each light byte goes out
static constexpr uint32_t LIGHT_SETTLE_TIMEOUT = 2000;

// A light press goes out no sooner than this after the last light byte, so after the previous press's
// second release (500 ms after it): the queue sends by due time, and a press ahead of those releases
// reads as one held press or gets the single release some openers revert
static constexpr uint32_t LIGHT_PRESS_SPACING = 750;

// A byte waiting in Secplus1's transmit queue, due at time (millis())
struct TxCommand {
    CommandType request;
    uint32_t time;
};

// Due times compare as signed differences, so the order holds across the millis() rollover
inline bool due_by(uint32_t time, uint32_t now) { return static_cast<int32_t>(now - time) >= 0; }

// The queue's order: the earliest due goes out first
struct FirstToSend {
    bool operator()(const TxCommand l, const TxCommand r) const { return static_cast<int32_t>(l.time - r.time) > 0; }
};

// The door command sequencing, door status, received command and wall panel emulation handling
// of Secplus1, split out so unit tests can build it against a fake host instead of ESPHome, as
// DoorControl is for RATGDOComponent. Host is the class that derives from this one (CRTP):
// Secplus1 on the device. The state still lives in Host, apart from the light settle state. The definitions are in secplus1_door_impl.h, compiled once in secplus1.cpp.
template <typename Host>
class Secplus1Door {
public:
    void door_action(DoorAction action);
    void light_action(LightAction action);
    // DoorControl calls off a door command not yet sent; none waits here (a toggle sequence is dropped
    // where it is stale)
    DoorAction cancel_queued_door_commands() { return DoorAction::UNKNOWN; }
    void drop_sequence();
    void set_door_moving(bool moving);
    void set_door_state_expiry();
    void cancel_door_state_expiry();
    // Restart the wall panel search sync() runs after boot: emulation starts if no panel shows up
    void start_wall_panel_search();
    // A command from the transmit queue is about to go out: queue its release, and after a light
    // byte hold off the light status for LIGHT_SETTLE_TIMEOUT. False for a cancelled light press,
    // which is dropped instead
    bool prepare_send(CommandType cmd);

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
    void toggle_door();
    // A QUERY_DOOR_STATUS response from the opener
    void door_status_received(uint8_t resp);
    // A command read from the bus, sent by the opener or the wall panel
    void handle_command(const RxCommand& cmd);
    void wall_panel_emulation(size_t index = 0);
    // A light press waits to go out (not one cancelled), or its settle window is open: light_state is
    // the state asked for
    bool light_settling();

    Host* host_() { return static_cast<Host*>(this); }
    // The RATGDOComponent the protocol reports to (RATGDOComponent itself in the tests' harness)
    auto* parent_() { return this->host_()->ratgdo_; }

    uint32_t light_command_at_ { 0 }; // start of the light settle window, 0 for none
    struct {
        uint8_t press_queued : 1; // a light press waits in the transmit queue
        uint8_t press_cancelled : 1; // that press is dropped instead of sent
        uint8_t press_echo : 1; // ESP32: a light press went out and its echo is not read yet
    } light_ { };
};

} // namespace esphome::ratgdo::secplus1

#endif // PROTOCOL_SECPLUSV1
