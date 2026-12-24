#pragma once

#include "esphome/core/helpers.h"
#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::ratgdo {

// The last door press sent, until a report answers it: which way it sends the door, and whether a
// state the opener reported shows its effect. SecplusSharedHooks (secplus_door.h) holds it for both
// Security+ protocols; when a press goes out, where it sends the door, and how long its answer may
// take, are the protocol's. Inlined into its few callers: a function costs more flash
class DoorPressSent {
public:
    // direction: where the press sends the door, UNKNOWN when that can be either way. stops_close: a
    // STOP for a closing door. before: the state the opener had reported
    void ESPHOME_ALWAYS_INLINE sent(DoorState direction, bool stops_close, DoorState before, uint32_t now)
    {
        this->ms_ = now;
        this->before_ = before;
        this->direction_ = direction;
        this->unanswered_ = true;
        this->stops_close_ = stops_close;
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

    // For a protocol that takes any new state after the press as its answer
    void answered() { this->unanswered_ = false; }

    bool unanswered() const { return this->unanswered_; }
    bool sent_within(uint32_t now, uint32_t wait_ms) const { return now - this->ms_ < wait_ms; }
    DoorState before() const { return this->before_; }
    DoorState direction() const { return this->direction_; }
    bool stops_close() const { return this->stops_close_; }

private:
    uint32_t ms_ { 0 }; // when it went out
    DoorState before_ { }; // the state reported then
    DoorState direction_ { }; // where it sends the door
    bool unanswered_ { false }; // no report has shown its effect yet, however long ago it went out
    bool stops_close_ { false }; // a STOP for a closing door
};
static_assert(sizeof(DoorPressSent) == 8, "a 32-bit stamp and four bytes");

} // namespace esphome::ratgdo
