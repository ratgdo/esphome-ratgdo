#pragma once

// Definitions for Secplus1Door (secplus1_door.h). secplus1.cpp defines RATGDO_SECPLUS1_DOOR_IMPL and
// includes this once; the guard keeps it out of the main.cpp ESPHome generates, which includes every
// header in the component. The including file supplies what door_control_impl.h lists for
// DoorControl (TAG, scheduler_ids, the ESP_LOG macros, millis()).
// Host supplies door_state, maybe_door_state, light_state, maybe_light_state, lock_state,
// maybe_lock_state, flags_ (door_moving, is_0x37_panel, wall_panel_starting),
// wall_panel_emulation_state_, wall_panel_emulation_start_, last_status_query_, enqueue_transmit(),
// toggle_lock(), pending_tx(), do_transmit_if_pending(), transmit_byte(), and ratgdo_->received() for
// each state, ratgdo_->set_timeout() and ratgdo_->cancel_timeout().

#ifdef RATGDO_SECPLUS1_DOOR_IMPL

#include "secplus1_door.h"

namespace esphome::ratgdo::secplus1 {

// How long a door press may go without a report of what it did
static constexpr uint32_t PRESS_REPORT_WAIT_MS = 2000;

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
bool Secplus1Door<Host>::goal_met_(DoorState s)
{
    switch (this->goal_) {
    case DoorAction::OPEN:
        return opening_or_open(s);
    case DoorAction::CLOSE:
        return closing_or_closed(s);
    default: { // STOP, or already moving the way of the command that waits behind it
        const DoorPending next = this->parent_()->door_pending_;
        return state_at_rest(s) || (s == DoorState::OPENING && next == DoorPending::OPEN)
            || (s == DoorState::CLOSING && (next == DoorPending::CLOSE || next == DoorPending::CLOSE_AFTER_STOP));
    }
    }
}

// At rest the door goes back the way it came
template <typename Host>
bool Secplus1Door<Host>::press_meets_goal_()
{
    return state_at_rest(this->host_()->maybe_door_state) && this->goal_ == this->press_goes_;
}

template <typename Host>
void Secplus1Door<Host>::end_goal_()
{
    this->goal_is_position_ = false;
    if (this->goal_ == DoorAction::UNKNOWN) {
        return; // a press that waits is a Toggle's
    }
    this->goal_ = DoorAction::UNKNOWN;
    if (this->door_press_ == DoorPress::QUEUED) {
        this->door_press_ = DoorPress::CANCELLED;
    }
}

template <typename Host>
void Secplus1Door<Host>::seek_goal_(bool press_now)
{
    if (this->goal_ == DoorAction::UNKNOWN) {
        return;
    }
    // The first of the two reports that confirm a state can meet the goal: nothing more is sent then
    const DoorState s = this->host_()->maybe_door_state;
    const bool met = this->goal_met_(s);
    if (met || s == DoorState::UNKNOWN || this->goal_last_press_) {
        if (met && this->goal_ == DoorAction::STOP && state_moving(s)) {
            this->parent_()->clear_pending_(); // what waits behind the STOP is done
        }
        const bool time_stop = this->goal_is_position_ && met && state_moving(s);
        this->end_goal_(); // a door that turns around later does so by itself, off an obstruction
        this->goal_is_position_ = time_stop; // once this report is confirmed
        return;
    }
    if (!press_now || this->door_press_ == DoorPress::QUEUED) {
        return; // not yet, or the goal's press has not gone out yet
    }
    if (this->goal_ == DoorAction::CLOSE && this->goal_presses_ != 0 && *this->parent_()->obstruction_state == ObstructionState::OBSTRUCTED) {
        // It may have reversed off what blocks the beam
        ESP_LOGW(TAG, "Obstructed, not closing again");
        this->end_goal_();
        return;
    }
    this->toggle_door();
}

template <typename Host>
void Secplus1Door<Host>::await_report_()
{
    this->parent_()->set_timeout(TIMEOUT_PRESS_REPORT, PRESS_REPORT_WAIT_MS, [this]() {
        // The press did nothing, or its reports were lost. A command that waited for them goes ahead; one
        // whose own press it was does not press again, nor does one long after its last report
        const bool unreported = this->press_unreported_;
        this->press_unreported_ = false;
        if (unreported) {
            ESP_LOGW(TAG, "No door state change after the press");
        }
        if (unreported && this->goal_presses_ == 0) {
            this->seek_goal_(true);
        } else {
            this->end_goal_();
        }
    });
}

template <typename Host>
void Secplus1Door<Host>::set_goal_(DoorAction goal)
{
    // The last command wins: it calls off a press not sent yet, which toggle_door() sends after all if
    // the new command needs one
    if (this->door_press_ != DoorPress::NONE) {
        this->door_press_ = DoorPress::CANCELLED;
    }
    this->goal_ = goal;
    this->goal_presses_ = 0;
    this->goal_last_press_ = false;
    this->parent_()->cancel_timeout(TIMEOUT_MOVE_TO_POSITION); // an earlier move's STOP
    // DoorControl times a position move's STOP from here. If the door may go the other way first, or a
    // press is out, door_status_received() has it timed when the door goes the way asked
    this->goal_is_position_ = this->parent_()->flags_.move_to_position && (this->press_unreported_ || !this->press_meets_goal_());
    if (this->goal_is_position_) {
        this->parent_()->flags_.move_to_position = false;
    }
    // What a press already out did is not known yet: its report decides, or the end of the wait for it
    if (!this->press_unreported_) {
        this->seek_goal_(true);
    }
}

template <typename Host>
void Secplus1Door<Host>::door_action(DoorAction action)
{
    ESP_LOG1(TAG, "Door action: %s, door state: %s", LOG_STR_ARG(DoorAction_to_string(action)), LOG_STR_ARG(DoorState_to_string(this->host_()->door_state)));
    if (action != DoorAction::TOGGLE) {
        this->set_goal_(action);
        return;
    }
    if (this->goal_ == DoorAction::UNKNOWN && this->door_press_ == DoorPress::QUEUED) {
        this->door_press_ = DoorPress::CANCELLED; // a second Toggle only calls off the first
        return;
    }
    this->goal_ = DoorAction::UNKNOWN;
    this->goal_is_position_ = false;
    this->toggle_door();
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

    const DoorState last = this->host_()->maybe_door_state;
    const bool changed = last != door_state;
    if (changed) {
        DoorAction goes = this->press_goes_;
        if (door_state != DoorState::STOPPED) {
            goes = opening_or_open(door_state) ? DoorAction::CLOSE : DoorAction::OPEN;
        }
        // At the end it was going to
        const bool arrived = state_moving(last) && door_state != DoorState::STOPPED && goes == this->press_goes_;
        if (this->goal_ == DoorAction::UNKNOWN || (this->goal_presses_ != 0 && !this->press_unreported_ && !arrived)) {
            // Not from a press of ratgdo's: someone at the wall, or the door itself. Leave it to them
            this->end_goal_();
        }
        this->press_unreported_ = false;
        this->press_goes_ = goes;
    }
    if (!this->confirm_(door_state, this->host_()->maybe_door_state, false)) {
        ESP_LOG1(TAG, "Door maybe %s, awaiting confirm", LOG_STR_ARG(DoorState_to_string(door_state)));
    } else {
        this->host_()->door_state = door_state;
        // Not off on a report from before the press, whose answer the polls have to bring in
        this->set_door_moving(state_moving(door_state) || this->press_unreported_ || this->goal_ != DoorAction::UNKNOWN);
        this->parent_()->received(door_state);
    }
    if (changed) {
        this->await_report_();
    }
    if (!this->press_unreported_) {
        // Someone at the wall may stop or turn the door while a press waits for the last one's release. So
        // press on a report that comes after it and still shows the same state
        this->seek_goal_(!changed && !(this->host_()->flags_.held & this->host_()->held_bit_(CommandType::TOGGLE_DOOR_PRESS)));
    }
    if (this->goal_is_position_ && this->goal_ == DoorAction::UNKNOWN && this->host_()->door_state == door_state) {
        this->goal_is_position_ = false;
        this->parent_()->flags_.move_to_position = true;
        this->parent_()->door_sent_(door_state == DoorState::OPENING ? DoorAction::OPEN : DoorAction::CLOSE);
    }
}

// Restart the wall panel search: if neither the door nor the light state comes in from a wall
// panel's polls and no panel starts up within 35 s, emulate one. force_emulate skips the search.
template <typename Host>
void Secplus1Door<Host>::start_wall_panel_search()
{
    this->host_()->wall_panel_emulation_state_ = WallPanelEmulationState::WAITING;
    this->host_()->wall_panel_emulation_start_ = millis();
    this->host_()->flags_.wall_panel_starting = false;
    this->host_()->door_state = DoorState::UNKNOWN;
    this->host_()->light_state = LightState::UNKNOWN;
    this->parent_()->cancel_timeout(TIMEOUT_WALL_PANEL_EMULATION);
    // No 0x39 poll goes out while the search runs, so the opener's answer would not be renewed
    this->drop_opener_obstruction(*this->parent_());
    this->wall_panel_emulation();
}

template <typename Host>
void Secplus1Door<Host>::wall_panel_emulation(size_t index)
{
    if (this->host_()->flags_.wall_panel_starting) {
        this->host_()->wall_panel_emulation_state_ = WallPanelEmulationState::WAITING;
    } else if (this->host_()->wall_panel_emulation_state_ == WallPanelEmulationState::WAITING) {
#ifdef RATGDO_FORCE_WALL_PANEL_EMULATION
        ESP_LOGD(TAG, "Forced wall panel emulation mode.");
        // The first byte still waits for the next 2 s check, so the opener has settled after boot
        this->host_()->wall_panel_emulation_state_ = WallPanelEmulationState::RUNNING;
#else
        ESP_LOGD(TAG, "Looking for security+ 1.0 wall panel...");

        if (this->host_()->door_state != DoorState::UNKNOWN || this->host_()->light_state != LightState::UNKNOWN) {
            ESP_LOG1(TAG, "Wall panel detected");
            return;
        }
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
        if (index >= SECPLUS1_POLLS_START && this->host_()->do_transmit_if_pending()) {
            // A queued byte took the poll's slot: the polls come a slot later
            this->poll_slot_taken(*this->parent_());
        } else {
            this->host_()->transmit_byte(progmem_read_byte(&secplus1_states[index]));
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
        this->press_unreported_ = true;
        if (this->goal_ != DoorAction::UNKNOWN) {
            this->goal_presses_++;
            // A door that then moves the other way turned around by itself. Decided here, as the door may
            // move while the press waits
            this->goal_last_press_ = this->goal_presses_ == GOAL_PRESSES || this->press_meets_goal_();
        }
        this->await_report_();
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
    if (cmd.req == CommandType::TOGGLE_DOOR_RELEASE || cmd.resp == 0x31) {
        if (this->host_()->wall_panel_emulation_state_ == WallPanelEmulationState::WAITING && this->host_()->door_state == DoorState::UNKNOWN && this->host_()->light_state == LightState::UNKNOWN) {
            ESP_LOGD(TAG, "wall panel is starting");
            this->host_()->flags_.wall_panel_starting = true;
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
        auto cmd = this->host_()->settle_front_();
        if (cmd && cmd.value() == CommandType::TOGGLE_LOCK_PRESS) {
            this->host_()->do_transmit_if_pending();
        } else {
            // inject door status request
            if (this->host_()->flags_.door_moving || (millis() - this->host_()->last_status_query_ > 10000)) {
                this->host_()->transmit_byte(static_cast<uint8_t>(CommandType::QUERY_DOOR_STATUS));
                this->host_()->last_status_query_ = millis();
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
}

} // namespace esphome::ratgdo::secplus1

#endif // RATGDO_SECPLUS1_DOOR_IMPL
