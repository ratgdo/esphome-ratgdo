#pragma once

// Definitions for Secplus1Door (secplus1_door.h). secplus1.cpp defines RATGDO_SECPLUS1_DOOR_IMPL and
// includes this once; the guard keeps it out of the main.cpp ESPHome generates, which includes every
// header in the component. The including file supplies what door_control_impl.h lists for
// DoorControl (TAG, scheduler_ids, the ESP_LOG macros, millis()).
// Host supplies door_state, maybe_door_state, light_state, maybe_light_state, lock_state,
// maybe_lock_state, flags_ (door_moving, is_0x37_panel), on_door_state_,
// wall_panel_emulation_state_, wall_panel_emulation_start_, last_status_query_, enqueue_transmit(),
// toggle_lock(), pending_tx(), do_transmit_if_pending(), transmit_byte(), and ratgdo_->received() for
// each state, ratgdo_->set_timeout() and ratgdo_->cancel_timeout().

#ifdef RATGDO_SECPLUS1_DOOR_IMPL

#include "secplus1_door.h"

namespace esphome::ratgdo::secplus1 {

// A byte that asks the opener for its state, from a wall panel or ratgdo
static constexpr bool is_poll(uint8_t byte)
{
    return byte >= static_cast<uint8_t>(CommandType::QUERY_DOOR_STATUS_0x37) && byte <= static_cast<uint8_t>(CommandType::QUERY_OTHER_STATUS);
}

// How long what waits for the next door state (on_door_state_) is kept
static constexpr uint32_t DOOR_STATE_WAIT_MS = 2000;

template <typename Host>
void Secplus1Door<Host>::set_door_state_expiry()
{
    this->parent_()->set_timeout(TIMEOUT_DOOR_STATE_EXPIRY, DOOR_STATE_WAIT_MS, [this]() {
        ESP_LOGW(TAG, "Door state callback expired, clearing");
        this->host_()->on_door_state_.clear();
    });
}

// door_moving makes ratgdo query the door status after every wall panel poll. The opener reports
// the door at rest, which clears it; behind a 0x37 wall panel it never answers (#723), so the
// flag also expires once any move would be over
template <typename Host>
void Secplus1Door<Host>::set_door_moving(bool moving)
{
    this->host_()->flags_.door_moving = moving;
    if (moving) {
        this->parent_()->set_timeout(TIMEOUT_DOOR_MOVING_EXPIRY, DOOR_MOVING_TIMEOUT, [this]() {
            ESP_LOGD(TAG, "No door-at-rest status after the move; polling at the idle rate");
            this->host_()->flags_.door_moving = false;
        });
    } else {
        this->parent_()->cancel_timeout(TIMEOUT_DOOR_MOVING_EXPIRY);
    }
}

template <typename Host>
void Secplus1Door<Host>::cancel_door_state_expiry()
{
    this->parent_()->cancel_timeout(TIMEOUT_DOOR_STATE_EXPIRY);
}

template <typename Host>
void Secplus1Door<Host>::on_door_state(void (*next)(Secplus1Door&, DoorState))
{
    this->host_()->on_door_state_([this, next](DoorState s) {
        next(*this, s);
        if (!this->host_()->on_door_state_.count()) {
            this->cancel_door_state_expiry();
        }
    });
    this->set_door_state_expiry();
}

// A new command replaces what the last one still had queued: its next toggle is stale
template <typename Host>
void Secplus1Door<Host>::drop_sequence()
{
    if (this->host_()->on_door_state_.count()) {
        ESP_LOGD(TAG, "Dropping the rest of the previous toggle sequence");
        this->host_()->on_door_state_.clear();
        this->cancel_door_state_expiry();
    }
}

template <typename Host>
void Secplus1Door<Host>::call_off_sequence_(DoorState state)
{
    const bool sequence = this->host_()->on_door_state_.count();
    this->drop_sequence();
    // At OPENING the toggle still waiting may be a Stop's
    if (state != DoorState::OPENING && this->host_()->maybe_door_state == state && this->door_press_ != DoorPress::NONE) {
        this->door_press_ = DoorPress::CANCELLED;
    } else if (sequence && state == DoorState::CLOSING) {
        // A toggle not called off may open the door: one stopped on its way down, or one that is
        // closing. Stop it then, and close it. With the toggle called off, a door that turns around does
        // so by itself, off an obstruction
        this->on_door_state([](Secplus1Door& door, DoorState s) {
            if (opening_or_open(s)) {
                door.toggle_door();
                door.on_door_state(toggle_if_stopped_);
            }
        });
    }
}

template <typename Host>
void Secplus1Door<Host>::door_action(DoorAction action)
{
    ESP_LOG1(TAG, "Door action: %s, door state: %s", LOG_STR_ARG(DoorAction_to_string(action)), LOG_STR_ARG(DoorState_to_string(this->host_()->door_state)));
    if (action == DoorAction::UNKNOWN) {
        return;
    }
    // An Open from STOPPED is under way (at CLOSING when a closing delay held the Close back)
    if (action == DoorAction::CLOSE && (this->host_()->door_state == DoorState::STOPPED || this->host_()->door_state == DoorState::CLOSING) && this->host_()->on_door_state_.count()) {
        // the Open's first toggle, sent or still waiting, closes a door stopped on its way up
        this->call_off_sequence_(DoorState::CLOSING);
        return;
    }
    this->drop_sequence();
    // The last command wins: it calls off a press not sent yet, which toggle_door() sends after all if
    // the new command needs one. A second Toggle only calls off the first
    const bool second_toggle = action == DoorAction::TOGGLE && this->door_press_ == DoorPress::TOGGLE;
    if (this->door_press_ != DoorPress::NONE) {
        this->door_press_ = DoorPress::CANCELLED;
    }
    if (second_toggle) {
        return;
    }

    if (action == DoorAction::TOGGLE) {
        this->toggle_door();
        this->door_press_ = DoorPress::TOGGLE;
    } else if (action == DoorAction::OPEN) {
        if (closing_or_closed(this->host_()->door_state)) {
            this->toggle_door();
        } else if (this->host_()->door_state == DoorState::STOPPED) {
            this->toggle_door(); // this starts closing door
            // When the outer callback fires and registers an inner callback,
            // on_door_state() replaces the outer's expiry with a new one for
            // the inner callback (same timeout ID = replace, not add).
            this->on_door_state([](Secplus1Door& door, DoorState s) {
                if (s == DoorState::CLOSING) {
                    // this changes direction of the door on some openers, on others it stops it
                    door.toggle_door();
                    door.on_door_state(toggle_if_stopped_);
                }
            });
        }
    } else if (action == DoorAction::CLOSE) {
        if (this->host_()->door_state == DoorState::OPEN) {
            this->toggle_door();
        } else if (this->host_()->door_state == DoorState::OPENING) {
            this->toggle_door(); // this switches to stopped
            // another toggle needed to close
            this->on_door_state(toggle_if_stopped_);
        } else if (this->host_()->door_state == DoorState::STOPPED) {
            this->toggle_door();
        }
    } else if (action == DoorAction::STOP) {
        if (this->host_()->door_state == DoorState::OPENING) {
            this->toggle_door();
        } else if (this->host_()->door_state == DoorState::CLOSING) {
            this->toggle_door(); // this switches to opening

            // another toggle needed to stop
            this->on_door_state([](Secplus1Door& door, DoorState s) {
                if (s == DoorState::OPENING) {
                    door.toggle_door();
                }
            });
        }
    }
}

// Until the opener's light status settles, light_state is the state asked for, so a repeated ON or
// OFF sends nothing and ON then OFF toggles back
template <typename Host>
void Secplus1Door<Host>::light_action(LightAction action)
{
    ESP_LOG1(TAG, "Light action: %s", LOG_STR_ARG(LightAction_to_string(action)));
    LightState& state = this->host_()->light_state;
    if (!(action == LightAction::TOGGLE || (action == LightAction::ON && state == LightState::OFF) || (action == LightAction::OFF && state == LightState::ON))) {
        return;
    }
    state = light_state_toggle(state);
    if (this->light_.press_queued) {
        // Last press wins: two presses back to back read as one held press, so an opposite request
        // cancels the press still waiting, and the next one sends it after all
        this->light_.press_cancelled = !this->light_.press_cancelled;
        return;
    }
    // Until the press goes out the polled status is the old state, however long the bus delays it
    this->light_.press_queued = true;
    // Not ahead of the previous press's releases: due LIGHT_PRESS_SPACING after the last light byte,
    // or now if that is longer ago. Compared as time elapsed, so a light byte whose status never
    // confirmed still reads as long ago after 2^31 ms, instead of as a press due weeks ahead
    auto now = millis();
    bool spaced = this->light_.timing && now - this->light_command_at_ < LIGHT_PRESS_SPACING;
    this->host_()->enqueue_transmit(CommandType::TOGGLE_LIGHT_PRESS, spaced ? this->light_command_at_ + LIGHT_PRESS_SPACING : now);
}

template <typename Host>
void Secplus1Door<Host>::lock_action(LockAction action)
{
    ESP_LOG1(TAG, "Lock action: %s", LOG_STR_ARG(LockAction_to_string(action)));
    if (action == LockAction::UNKNOWN) {
        return;
    }
    if (
        action == LockAction::TOGGLE || (action == LockAction::LOCK && this->host_()->lock_state == LockState::UNLOCKED) || (action == LockAction::UNLOCK && this->host_()->lock_state == LockState::LOCKED)) {
        this->host_()->toggle_lock();
    }
}

template <typename Host>
bool Secplus1Door<Host>::light_settling()
{
    return (this->light_.press_queued && !this->light_.press_cancelled) || this->light_.releases_due != 0 || (this->light_.timing && millis() - this->light_command_at_ < LIGHT_SETTLE_TIMEOUT);
}

template <typename Host>
void Secplus1Door<Host>::toggle_door()
{
    if (state_at_rest(this->host_()->door_state)) {
        this->set_door_moving(true);
    }
    const bool still_waiting = this->door_press_ != DoorPress::NONE;
    this->door_press_ = DoorPress::QUEUED;
    if (still_waiting) {
        return; // the last command wins: the press still waiting, called off or not, is its press
    }
    this->host_()->enqueue_transmit(CommandType::TOGGLE_DOOR_PRESS);
    if (!this->host_()->flags_.is_0x37_panel) {
        this->host_()->enqueue_transmit(CommandType::QUERY_DOOR_STATUS, millis() + 600);
    }
}

template <typename Host>
void Secplus1Door<Host>::door_status_received(uint8_t resp)
{
    DoorState door_state;
    auto val = resp & 0x7;
    // 000 0x0 stopped
    // 001 0x1 opening, e.g. 0x01 / 0x11 (0x51 is closed at rest on some openers, #582)
    // 010 0x2 open
    // 100 0x4 closing
    // 101 0x5 closed
    // 110 0x6 stopped

    if (val == 0x2) {
        door_state = DoorState::OPEN;
    } else if (val == 0x5) {
        door_state = DoorState::CLOSED;
    } else if (val == 0x0 || val == 0x6) {
        door_state = DoorState::STOPPED;
    } else if (val == 0x1) {
        door_state = (resp == 0x51) ? DoorState::CLOSED : DoorState::OPENING;
    } else if (val == 0x4) {
        door_state = DoorState::CLOSING;
    } else {
        door_state = DoorState::UNKNOWN;
    }

    if ((resp >= 0x30 && resp <= 0x3A) || door_state == DoorState::UNKNOWN) {
        ESP_LOG1(TAG, "Invalid door status: %02X", resp);
        return;
    }

    if (this->host_()->maybe_door_state != door_state) {
        this->host_()->on_door_state_.trigger(door_state);
    }

    if (!this->host_()->flags_.is_0x37_panel && door_state != this->host_()->maybe_door_state) {
        this->host_()->maybe_door_state = door_state;
        ESP_LOG1(TAG, "Door maybe %s, awaiting confirm", LOG_STR_ARG(DoorState_to_string(door_state)));
    } else {
        this->host_()->maybe_door_state = door_state;
        this->host_()->door_state = door_state;
        if (state_at_rest(this->host_()->door_state)) {
            this->set_door_moving(false);
        } else if (state_moving(this->host_()->door_state)) {
            this->set_door_moving(true);
        }
        this->parent_()->received(door_state);
    }
}

// Restart the wall panel search: if neither the door nor the light state comes in from a wall
// panel's polls and no panel starts up within 35 s, emulate one. Once a panel was seen nothing
// emulates one until a restart: one that went silent has a wiring problem.
// emulate_wall_panel "always" skips the search; "never" starts as if a panel was seen
template <typename Host>
void Secplus1Door<Host>::start_wall_panel_search()
{
    this->host_()->door_state = DoorState::UNKNOWN;
    this->host_()->light_state = LightState::UNKNOWN;
    // No 0x39 poll goes out while the search runs, so the opener's answer would not be renewed
    this->drop_opener_obstruction(*this->parent_());
    if constexpr (EMULATE_WALL_PANEL != EmulateWallPanel::NEVER) {
        if (this->host_()->wall_panel_emulation_state_ != WallPanelEmulationState::PANEL_SEEN) {
            this->host_()->wall_panel_emulation_state_ = WallPanelEmulationState::WAITING;
        }
        this->host_()->wall_panel_emulation_start_ = millis();
        this->panel_window_slots_ = 0;
        this->panel_polls_ = 0;
        this->parent_()->cancel_timeout(TIMEOUT_WALL_PANEL_EMULATION);
        this->wall_panel_emulation();
    }
}

template <typename Host>
void Secplus1Door<Host>::wall_panel_emulation(size_t index)
{
    if (this->host_()->wall_panel_emulation_state_ == WallPanelEmulationState::WAITING) {
#ifdef RATGDO_FORCE_WALL_PANEL_EMULATION
        ESP_LOGD(TAG, "Forced wall panel emulation mode.");
        // The first byte still waits for the next 2 s check, so the opener has settled after boot
        this->host_()->wall_panel_emulation_state_ = WallPanelEmulationState::RUNNING;
#else
        ESP_LOGD(TAG, "Looking for security+ 1.0 wall panel...");

        if (millis() - this->host_()->wall_panel_emulation_start_ > 35000) {
            ESP_LOGD(TAG, "No wall panel detected. Switching to emulation mode.");
            this->host_()->wall_panel_emulation_state_ = WallPanelEmulationState::RUNNING;
        }
#endif

        this->parent_()->set_timeout(TIMEOUT_WALL_PANEL_EMULATION, 2000, [this] {
            this->wall_panel_emulation();
        });
        return;
    } else if (this->host_()->wall_panel_emulation_state_ == WallPanelEmulationState::RUNNING) {
        if (this->panel_window_slots_-- == 0) {
            this->panel_window_slots_ = LATE_PANEL_WINDOW - 1;
            this->panel_polls_ = 0;
        }
        if (index >= SECPLUS1_POLLS_START && this->host_()->do_transmit_if_pending()) {
            // A queued byte took the poll's slot: the polls come a slot later
            this->poll_slot_taken(*this->parent_());
        } else {
            this->send_byte(progmem_read_byte(&secplus1_states[index]));
            index += 1;
            if (index == std::size(secplus1_states)) {
                index = SECPLUS1_POLLS_START;
            }
        }
        this->parent_()->set_timeout(TIMEOUT_WALL_PANEL_EMULATION, 250, [this, index] {
            this->wall_panel_emulation(index);
        });
    }
}

// A poll that ratgdo did not send: a wall panel's, or noise. During the search a panel is there once
// the door or light state is known, while emulating after LATE_PANEL_POLLS of them
template <typename Host>
void Secplus1Door<Host>::panel_poll_heard_()
{
    if (this->emulating()) {
        if (++this->panel_polls_ == LATE_PANEL_POLLS) {
            this->panel_seen_();
        }
    } else if (this->host_()->door_state != DoorState::UNKNOWN || this->host_()->light_state != LightState::UNKNOWN) {
        this->panel_seen_();
    }
}

template <typename Host>
void Secplus1Door<Host>::panel_seen_()
{
    if constexpr (EMULATE_WALL_PANEL == EmulateWallPanel::AUTO) {
        if (this->host_()->wall_panel_emulation_state_ != WallPanelEmulationState::PANEL_SEEN) {
            ESP_LOGD(TAG, "Wall panel detected");
            this->host_()->wall_panel_emulation_state_ = WallPanelEmulationState::PANEL_SEEN;
        }
    }
}

template <typename Host>
bool Secplus1Door<Host>::take_cancelled(CommandType cmd)
{
    if (cmd == CommandType::TOGGLE_DOOR_PRESS && this->door_press_ == DoorPress::CANCELLED) {
        this->door_press_ = DoorPress::NONE;
        return true;
    }
    if (cmd == CommandType::TOGGLE_LIGHT_PRESS && this->light_.press_cancelled) {
        this->light_.press_queued = false;
        this->light_.press_cancelled = false;
        return true;
    }
    return false;
}

template <typename Host>
void Secplus1Door<Host>::on_send(CommandType cmd)
{
    if (cmd == CommandType::TOGGLE_DOOR_PRESS) {
        this->door_press_ = DoorPress::NONE;
    }
    bool light_press = cmd == CommandType::TOGGLE_LIGHT_PRESS;
    if (light_press) {
        this->light_.press_queued = false;
        this->light_.releases_due = LIGHT_RELEASES;
    } else if (cmd == CommandType::TOGGLE_LIGHT_RELEASE && this->light_.releases_due != 0) {
        this->light_.releases_due--;
    }
#ifndef USE_ESP8266
    // Only a light press has an echo to drop (read before its release goes out); any other byte
    // going out clears it
    this->light_.press_echo = light_press;
#endif
    if (light_press || cmd == CommandType::TOGGLE_LIGHT_RELEASE) {
        // The settle window runs from the last light byte, however long a busy bus held it
        this->light_command_at_ = millis();
        this->light_.byte_sent = true;
        this->light_.timing = true;
    }
}

template <typename Host>
template <typename T>
bool Secplus1Door<Host>::confirm_(T state, T& maybe, bool force)
{
    bool confirmed = force || this->host_()->flags_.is_0x37_panel || state == maybe;
    maybe = state;
    return confirmed;
}

template <typename Host>
void Secplus1Door<Host>::handle_command(const RxCommand& cmd)
{
    // ratgdo reads back what it sends: only what it did not send tells of a wall panel
    const bool own = static_cast<uint8_t>(cmd.req) == this->own_byte_;
    if (own) {
        this->own_byte_ = 0;
    }
    if (cmd.req == CommandType::TOGGLE_DOOR_RELEASE || cmd.resp == 0x31) {
        if (!own && this->host_()->wall_panel_emulation_state_ == WallPanelEmulationState::WAITING) {
            this->panel_seen_(); // it is starting
        }
        if (cmd.req == CommandType::TOGGLE_DOOR_RELEASE) {
            this->parent_()->received(ButtonState::RELEASED);
        }
        return;
    } else if (cmd.req == CommandType::QUERY_DOOR_STATUS) {
        this->door_status_received(cmd.resp);
    } else if (cmd.req == CommandType::QUERY_DOOR_STATUS_0x37) {
        if (!this->host_()->flags_.is_0x37_panel) {
            this->host_()->flags_.is_0x37_panel = true;
            // The opener's answer from before no longer comes every cycle
            this->drop_opener_obstruction(*this->parent_());
        }
        // While emulating, the slots ask for the status and send the presses; a byte sent here too could
        // go out just before a slot, and own_byte_ holds only one of them
        if (!this->emulating()) {
            auto cmd = this->host_()->settle_front_();
            if (cmd && cmd.value() == CommandType::TOGGLE_LOCK_PRESS) {
                this->host_()->do_transmit_if_pending();
            } else {
                // inject door status request
                if (this->host_()->flags_.door_moving || (millis() - this->host_()->last_status_query_ > 10000)) {
                    this->send_byte(static_cast<uint8_t>(CommandType::QUERY_DOOR_STATUS));
                    this->host_()->last_status_query_ = millis();
                }
            }
        }
    } else if (cmd.req == CommandType::QUERY_OTHER_STATUS) {
        LightState light_state = to_LightState((cmd.resp >> 2) & 1, LightState::UNKNOWN);

        // The first reading after a light settle window is published as is, then two polls confirm again
        if (this->confirm_(light_state, this->host_()->maybe_light_state, this->light_.byte_sent) && !this->light_settling()) {
            this->light_.byte_sent = false;
            this->host_()->light_state = light_state;
            this->parent_()->received(light_state);
        }

        LockState lock_state = to_LockState((~cmd.resp >> 3) & 1, LockState::UNKNOWN);
        if (this->confirm_(lock_state, this->host_()->maybe_lock_state, false)) {
            this->host_()->lock_state = lock_state;
            this->parent_()->received(lock_state);
        }
    } else if (cmd.req == CommandType::OBSTRUCTION) {
        ObstructionState obstruction_state = cmd.resp == 0 ? ObstructionState::CLEAR : ObstructionState::OBSTRUCTED;
        if (this->host_()->flags_.is_0x37_panel) {
            // not known to poll 0x39 every cycle: a fallback until the beam pin is detected
            this->parent_()->received(obstruction_state);
        } else {
            this->opener_obstruction(*this->parent_(), obstruction_state);
        }
    } else if (cmd.req == CommandType::TOGGLE_LIGHT_PRESS) {
#ifndef USE_ESP8266
        // The ESP32 UART reads back ratgdo's own press (the ESP8266 drops its echoes in read_command())
        if (this->light_.press_echo) {
            this->light_.press_echo = false;
            return;
        }
#endif
        // motion was detected, or the light toggle button was pressed
        // either way it's ok to trigger motion detection
        if (this->host_()->light_state == LightState::OFF) {
            this->parent_()->received(MotionState::DETECTED);
        }
    } else if (cmd.req == CommandType::TOGGLE_DOOR_PRESS) {
        this->set_door_moving(true);
        this->parent_()->received(ButtonState::PRESSED);
    }
    // After its answer was read, which can be what makes the state known
    if (EMULATE_WALL_PANEL == EmulateWallPanel::AUTO && !own && is_poll(static_cast<uint8_t>(cmd.req))) {
        this->panel_poll_heard_();
    }
}

} // namespace esphome::ratgdo::secplus1

#endif // RATGDO_SECPLUS1_DOOR_IMPL
