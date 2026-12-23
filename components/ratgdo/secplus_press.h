#pragma once

#include "esphome/core/helpers.h"
#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::ratgdo {

// The last door press sent, until a report answers it: which way it sends the door, and whether a
// state the opener reported shows its effect. Any Security+ protocol can hold one; when a press goes
// out, and how long its answer may take, are the protocol's. Inlined into its few callers: a function
// costs more flash
class DoorPressSent {
public:
    // headed: where the door was headed then, as a press before this one, unanswered, may be moving it
    // already. reported: the opener's own state then
    void ESPHOME_ALWAYS_INLINE sent(DoorAction action, DoorState headed, DoorState reported, uint32_t now)
    {
        *this = DoorPressSent { now, reported, direction_of_(action, headed), true, action == DoorAction::STOP && headed == DoorState::CLOSING };
    }

    // A state the opener reported. It answers the press if it shows its effect: a move its way or its
    // end, or for a STOP or an unknown toggle a change. A new STOPPED also does (the wall stopped it)
    void ESPHOME_ALWAYS_INLINE reported(DoorState door_state)
    {
        bool answers;
        switch (this->direction_) {
        case DoorState::OPENING:
            answers = opening_or_open(door_state);
            break;
        case DoorState::CLOSING:
            answers = closing_or_closed(door_state);
            break;
        default:
            if (this->stops_close_ && door_state == DoorState::CLOSING) {
                this->before_ = door_state; // the Close's report, come late, or the opener ignored the STOP
            }
            answers = door_state != this->before_;
        }
        if (answers || (door_state == DoorState::STOPPED && this->before_ != DoorState::STOPPED)) {
            this->unanswered_ = false;
        }
    }

    // No report has shown its effect yet. The protocol asks sent_within() too: past its wait none will
    bool unanswered() const { return this->unanswered_; }
    bool sent_within(uint32_t now, uint32_t wait_ms) const { return now - this->ms_ < wait_ms; }
    // Where it sends the door; UNKNOWN for a Toggle that can go either way
    DoorState direction() const { return this->direction_; }
    // A STOP for a closing door
    bool stops_close() const { return this->stops_close_; }

    constexpr DoorPressSent() = default;

private:
    constexpr DoorPressSent(uint32_t ms, DoorState before, DoorState direction, bool unanswered, bool stops_close)
        : ms_(ms)
        , before_(before)
        , direction_(direction)
        , unanswered_(unanswered)
        , stops_close_(stops_close)
    {
    }

    static DoorState ESPHOME_ALWAYS_INLINE direction_of_(DoorAction action, DoorState from)
    {
        switch (action) {
        case DoorAction::OPEN:
            return from == DoorState::OPEN ? DoorState::OPEN : DoorState::OPENING;
        case DoorAction::CLOSE:
            return from == DoorState::CLOSED ? DoorState::CLOSED : DoorState::CLOSING;
        case DoorAction::TOGGLE:
            // From an end a toggle goes the other way; from STOPPED or moving, either way
            if (from == DoorState::OPEN) {
                return DoorState::CLOSING;
            }
            return from == DoorState::CLOSED ? DoorState::OPENING : DoorState::UNKNOWN;
        default:
            return DoorState::STOPPED; // a STOP
        }
    }

    uint32_t ms_ { 0 }; // when it went out
    DoorState before_ { }; // the state reported then
    DoorState direction_ { }; // where it sends the door
    bool unanswered_ { false }; // no report has shown its effect yet
    bool stops_close_ { false }; // a STOP for a closing door
};
static_assert(sizeof(DoorPressSent) == 8, "a 32-bit stamp and four bytes");

} // namespace esphome::ratgdo
