#pragma once

// Definitions for Secplus1Door (secplus1_door.h). secplus1.cpp defines RATGDO_SECPLUS1_DOOR_IMPL and
// includes this once; the guard keeps it out of the main.cpp ESPHome generates, which includes every
// header in the component. The including file supplies what door_control_impl.h lists for
// DoorControl (TAG, scheduler_ids, the ESP_LOG macros, millis()).
// Host supplies door_state, maybe_door_state, light_state, maybe_light_state, lock_state,
// maybe_lock_state, flags_ (door_moving, is_0x37_panel),
// wall_panel_emulation_state_, wall_panel_emulation_start_, last_status_query_, enqueue_transmit(),
// toggle_lock(), settle_front_(), do_transmit_if_pending(), transmit_byte(), and ratgdo_->received() for
// each state, ratgdo_->obstruction_state, ratgdo_->door_move_delta, ratgdo_->flags_.move_to_position,
// ratgdo_->door_pending_, ratgdo_->set_timeout() and ratgdo_->cancel_timeout().
// DoorControl supplies door_action(), door_sent_(), arm_pending_expiry_(), effective_state_() and
// door_command_removed().

#ifdef RATGDO_SECPLUS1_DOOR_IMPL

#include "secplus1_door.h"

namespace esphome::ratgdo::secplus1 {

// A byte that asks the opener for its state, from a wall panel or ratgdo
static constexpr bool is_poll(uint8_t byte)
{
    return byte >= static_cast<uint8_t>(CommandType::QUERY_DOOR_STATUS_0x37) && byte <= static_cast<uint8_t>(CommandType::QUERY_OTHER_STATUS);
}

template <typename Host>
void Secplus1Door<Host>::set_door_state_expiry()
{
    this->parent_()->set_timeout(TIMEOUT_DOOR_STATE_EXPIRY, PRESS_ANSWER_WAIT_MS, [this]() {
        ESP_LOGW(TAG, "Door state callback expired, clearing");
        this->press_ignored_();
        this->run_waiting_(DoorState::UNKNOWN);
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
    this->next_ = next;
    // The last press's wait must not end this one, whose press can be held by a busy bus:
    // door_press_sent_() starts it
    this->cancel_door_state_expiry();
}

// A new command replaces what the last one still had queued: its next toggle is stale
template <typename Host>
void Secplus1Door<Host>::drop_sequence()
{
    if (this->next_ != nullptr) {
        ESP_LOGD(TAG, "Dropping the rest of the previous toggle sequence");
        this->next_ = nullptr;
        this->cancel_door_state_expiry();
    }
}

template <typename Host>
bool Secplus1Door<Host>::press_allowed_()
{
    auto& door = *this->parent_();
    if (*door.obstruction_state != ObstructionState::OBSTRUCTED) {
        return true;
    }
    const DoorState state = door.effective_state_();
    bool allowed;
    if (state == DoorState::CLOSING) {
        // It stops or turns the door. The opener may not do so, and holding the press back closes it
        allowed = this->press_for_ != DoorAction::CLOSE;
    } else if (this->press_for_ == DoorAction::STOP) {
        // It would start a door at rest. Only the user's own: not the one that ends a move to a position
        // or comes before another command
        const DoorPending next = door.door_pending_;
        allowed = state == DoorState::OPENING && !this->correcting_ && (next == DoorPending::NONE || next == DoorPending::STOP);
    } else {
        // Only a press that opens the door. From a stop only an Open: a Toggle is left out
        allowed = (state == DoorState::CLOSED && this->press_for_ != DoorAction::CLOSE)
            || (state == DoorState::STOPPED && this->moved_down_ && this->press_for_ == DoorAction::OPEN);
    }
    if (!allowed) {
        ESP_LOGW(TAG, "Beam blocked, %s press not sent", LOG_STR_ARG(DoorAction_to_string(this->press_for_)));
    }
    return allowed;
}

template <typename Host>
void Secplus1Door<Host>::wait_for_answer_(DoorAction action)
{
    this->waiting_ = action;
    this->set_door_state_expiry();
}

template <typename Host>
DoorAction Secplus1Door<Host>::stop_waiting_()
{
    const DoorAction action = this->waiting_;
    if (action != DoorAction::UNKNOWN) {
        this->waiting_ = DoorAction::UNKNOWN;
        this->cancel_door_state_expiry();
    }
    return action;
}

template <typename Host>
void Secplus1Door<Host>::run_waiting_(DoorState s)
{
    if (auto* next = std::exchange(this->next_, nullptr)) {
        this->cancel_door_state_expiry(); // next may register another step
        next(*this, s);
    }
    this->door_action(this->waiting_); // which clears it
}

template <typename Host>
void Secplus1Door<Host>::door_press_skipped()
{
    this->drop_sequence();
    if (press_unanswered(*this->parent_()) && state_moving(this->press_out_.direction())) {
        this->on_door_state(send_if_wrong_way_);
        this->set_door_state_expiry(); // the press is out already
    }
}

template <typename Host>
DoorAction Secplus1Door<Host>::cancel_queued_door_commands()
{
    this->to_position_ = false;
    this->correcting_ = false; // every new command comes by here, one ratgdo sends after a delay does not
    DoorAction removed = this->stop_waiting_();
    const bool queued = this->door_press_ == DoorPress::QUEUED;
    if (queued) {
        this->door_press_ = DoorPress::CANCELLED;
        removed = this->press_for_;
    }
    if (queued || this->press_for_ != DoorAction::STOP) { // a STOP already out can need its second toggle
        this->drop_sequence();
    }
    if (removed != DoorAction::UNKNOWN) {
        this->parent_()->door_command_removed(removed);
    }
    return removed;
}

template <typename Host>
void Secplus1Door<Host>::door_action(DoorAction action)
{
    if (action == DoorAction::UNKNOWN) {
        return;
    }
    this->stop_waiting_(); // DoorControl can send what waited behind a STOP held here
    if (!press_unanswered(*this->parent_())) {
        this->press_ignored_();
    }
    // The newest report, also before a second one confirms it; none since a sync
    const DoorState state = this->host_()->door_state == DoorState::UNKNOWN ? DoorState::UNKNOWN : this->host_()->maybe_door_state;
    ESP_LOG1(TAG, "Door action: %s, door state: %s", LOG_STR_ARG(DoorAction_to_string(action)), LOG_STR_ARG(DoorState_to_string(state)));
    const bool open_unsent = this->door_press_ != DoorPress::NONE && this->press_for_ == DoorAction::OPEN;
    this->drop_sequence();
    // The last command wins: it calls off a press not sent yet, which toggle_door() sends after all if
    // the new command needs one
    if (this->door_press_ != DoorPress::NONE) {
        this->door_press_ = DoorPress::CANCELLED;
    }

    if (action == DoorAction::STOP && this->to_position_) {
        this->correcting_ = true; // the one that ends the move: a user's Stop has ended it already
    }
    if (action == DoorAction::TOGGLE) {
        this->toggle_door(action);
    } else if (this->press_out_.unanswered()) { // and not too old, see above
        this->wait_for_answer_(action); // what the door does then decides
        return;
    } else if (action == DoorAction::OPEN) {
        if (closing_or_closed(state) || state == DoorState::STOPPED) {
            this->toggle_door(action);
        }
        if (state == DoorState::STOPPED) {
            this->on_door_state(turn_if_wrong_way_);
        } else if (state == DoorState::CLOSING) {
            this->on_door_state(toggle_if_stopped_); // some openers turn the door, others stop it
        }
    } else if (action == DoorAction::CLOSE) {
        if (opening_or_open(state) || state == DoorState::STOPPED) {
            this->toggle_door(action);
        }
        if (state == DoorState::OPENING) {
            this->on_door_state(toggle_if_stopped_); // this switches to stopped
        } else if (state == DoorState::STOPPED && (open_unsent || this->moved_down_ || !this->move_seen_)) {
            // From a stop on its way down the press opens the door. A press that takes the place of an
            // Open not sent yet may too
            this->on_door_state(turn_if_wrong_way_);
        }
    } else if (action == DoorAction::STOP && state_moving(state)) {
        this->toggle_door(action);
        if (state == DoorState::CLOSING) {
            this->on_door_state(stop_if_opening_);
        }
    }
    if (this->door_press_ != DoorPress::QUEUED) {
        // It takes no press. DoorControl queues what waits behind a STOP only after this
        if (action == DoorAction::STOP) {
            this->parent_()->arm_pending_expiry_();
        } else {
            this->press_for_ = action;
            this->time_command_(false);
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
    const bool toggles = action == LightAction::TOGGLE || (action == LightAction::ON && state == LightState::OFF)
        || (action == LightAction::OFF && state == LightState::ON);
    if (!toggles) {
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
void Secplus1Door<Host>::toggle_door(DoorAction action)
{
    this->press_for_ = action;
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

// No answer to the last press comes any more: the door did not move, and its last move is the one before
template <typename Host>
void Secplus1Door<Host>::press_ignored_()
{
    if (this->press_out_.unanswered() && this->host_()->maybe_door_state == DoorState::STOPPED && state_moving(this->press_out_.direction())) {
        this->moved_down_ = !this->moved_down_;
    }
    this->press_out_.answered();
}

template <typename Host>
void Secplus1Door<Host>::door_press_sent_()
{
    this->door_press_ = DoorPress::NONE;
    // Where it sends the door. UNKNOWN from CLOSING: some openers stop the door, others turn it
    const DoorState from = this->parent_()->effective_state_();
    DoorState direction = from == DoorState::OPENING ? DoorState::STOPPED : DoorState::UNKNOWN;
    if (state_at_rest(from)) {
        this->moved_down_ = from == DoorState::OPEN || (from == DoorState::STOPPED && !this->moved_down_);
        direction = this->moved_down_ ? DoorState::CLOSING : DoorState::OPENING;
    }
    this->press_out_.sent(direction, false, this->host_()->maybe_door_state, millis());
    if (this->next_ != nullptr) {
        this->set_door_state_expiry(); // a busy bus can hold the press
    }
    this->time_command_(true);
}

// The door is left as it is, also by the STOP of a move to a position
template <typename Host>
void Secplus1Door<Host>::give_up_press_()
{
    this->cancel_queued_door_commands();
    this->parent_()->cancel_timeout(scheduler_ids::TIMEOUT_MOVE_TO_POSITION);
}

// DoorControl's timers for the command, from now. Each press of a move to a position times it again:
// the first ones may have sent the door the other way, or stopped it
template <typename Host>
void Secplus1Door<Host>::time_command_(bool pressed)
{
    // Not the STOP that ends it
    this->to_position_ = (this->to_position_ || this->parent_()->flags_.move_to_position) && this->press_for_ != DoorAction::STOP;
    this->parent_()->flags_.move_to_position = this->to_position_;
    // The position shown follows the way the door goes, which is not always the way asked
    const float delta = this->parent_()->door_move_delta;
    this->parent_()->door_sent_(this->press_for_, pressed);
    this->parent_()->door_move_delta = delta;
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

    const bool changed = this->host_()->maybe_door_state != door_state;
    const bool confirmed = this->confirm_(door_state, this->host_()->maybe_door_state, false);
    if (changed) {
        // With one button, whatever the door does after a press answers it
        this->press_out_.answered();
        if (door_state != DoorState::STOPPED) {
            this->moved_down_ = closing_or_closed(door_state);
            this->move_seen_ = true;
        } else if (this->correcting_ && this->door_press_ == DoorPress::QUEUED) {
            // Someone else stopped the door before the correction's press: leave it so
            this->give_up_press_();
        }
        // The next step waits for what its own press does
        if (this->door_press_ != DoorPress::QUEUED) {
            this->run_waiting_(door_state);
        }
    }

    if (!confirmed) {
        ESP_LOG1(TAG, "Door maybe %s, awaiting confirm", LOG_STR_ARG(DoorState_to_string(door_state)));
    } else {
        const DoorState before = this->host_()->door_state;
        this->host_()->door_state = door_state;
        // Not off on a report from before a press takes effect: the polls have to bring in its answer
        const bool moving = state_moving(door_state) || this->door_press_ == DoorPress::QUEUED || press_unanswered(*this->parent_());
        this->set_door_moving(moving);
        if (this->to_position_ && !moving) {
            // A move that ended, also from the wall, is over. A slow opener can still answer its press
            this->to_position_ = false;
            if (!this->press_out_.unanswered()) {
                this->parent_()->cancel_timeout(scheduler_ids::TIMEOUT_MOVE_TO_POSITION);
            }
        }
        this->parent_()->received(door_state);
        if (this->to_position_ && state_moving(door_state)) {
            const bool opens = door_state == DoorState::OPENING;
            const bool asked = opens == (this->press_for_ == DoorAction::OPEN);
            if (opens && !asked) {
                // A STOP would leave it further away, on its way open. One that closes is stopped
                this->parent_()->cancel_timeout(scheduler_ids::TIMEOUT_MOVE_TO_POSITION);
            }
            if (before == (opens ? DoorState::CLOSING : DoorState::OPENING)) {
                if (asked && this->press_out_.before() == before) {
                    // ratgdo's press turned the door, which ended the move's timer
                    this->time_command_(false);
                    this->correcting_ = true; // so its STOP is known not to be a user's
                }
                this->to_position_ = false; // a later turn is not ratgdo's
            }
        }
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
        this->late_panel_ = { };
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
        if (this->late_panel_.window_slots-- == 0) {
            this->late_panel_ = { .window_slots = LATE_PANEL_WINDOW - 1, .polls = 0 };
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
        if (++this->late_panel_.polls == LATE_PANEL_POLLS) {
            this->panel_seen_();
        }
    } else if (this->host_()->wall_panel_emulation_state_ == WallPanelEmulationState::WAITING && (this->host_()->door_state != DoorState::UNKNOWN || this->host_()->light_state != LightState::UNKNOWN)) {
        this->panel_seen_();
    }
}

template <typename Host>
void Secplus1Door<Host>::panel_seen_()
{
    if constexpr (EMULATE_WALL_PANEL == EmulateWallPanel::AUTO) {
        ESP_LOGD(TAG, "Wall panel detected");
        this->host_()->wall_panel_emulation_state_ = WallPanelEmulationState::PANEL_SEEN;
    }
}

template <typename Host>
bool Secplus1Door<Host>::take_cancelled(CommandType cmd)
{
    if (cmd == CommandType::TOGGLE_DOOR_PRESS) {
        if (this->door_press_ == DoorPress::QUEUED && !this->press_allowed_()) {
            this->give_up_press_();
        }
        if (this->door_press_ == DoorPress::CANCELLED) {
            this->door_press_ = DoorPress::NONE;
            return true;
        }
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
        this->door_press_sent_();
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
            } else if (this->host_()->flags_.door_moving || (millis() - this->host_()->last_status_query_ > 10000)) {
                // inject door status request
                this->send_byte(static_cast<uint8_t>(CommandType::QUERY_DOOR_STATUS));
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
    // After its answer was read, which can be what makes the state known
    if (EMULATE_WALL_PANEL == EmulateWallPanel::AUTO && !own && is_poll(static_cast<uint8_t>(cmd.req))) {
        this->panel_poll_heard_();
    }
}

} // namespace esphome::ratgdo::secplus1

#endif // RATGDO_SECPLUS1_DOOR_IMPL
