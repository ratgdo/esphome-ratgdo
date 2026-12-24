#pragma once

#ifdef PROTOCOL_SECPLUSV1

#include <cstdint>

namespace esphome::ratgdo::secplus1 {

// The opener's light or lock status can lag a press and bounce while it settles, so the polled status
// is ignored while a press or its releases wait to go out, and this long after the last byte goes out
static constexpr uint32_t BUTTON_SETTLE_TIMEOUT = 2000;

// The door, light or lock press in the transmit queue, one of each at most
enum class QueuedPress : uint8_t {
    NONE,
    QUEUED,
    CANCELLED, // dropped instead of sent
};

// ratgdo's presses of the light or the lock button, from the command until the opener's status can be
// trusted again. Each press changes the light or the lock, so while one waits to go out the last
// command wins by calling it off, or by sending it after all. The caller keeps the state asked for
class ButtonPresses {
public:
    // The state asked for changed. True if that takes a new press in the transmit queue
    bool ask()
    {
        const QueuedPress before = this->press_;
        this->press_ = before == QueuedPress::QUEUED ? QueuedPress::CANCELLED : QueuedPress::QUEUED;
        return before == QueuedPress::NONE;
    }
    // The press is the next byte to go out: true if it was called off, and is dropped instead
    bool take_cancelled()
    {
        if (this->press_ != QueuedPress::CANCELLED) {
            return false;
        }
        this->press_ = QueuedPress::NONE;
        return true;
    }
    // The press went out (releases: how many follow it), or one of its releases (0)
    void byte_sent(uint8_t releases, uint32_t now)
    {
        if (releases != 0) {
            this->press_ = QueuedPress::NONE;
            this->stage_ = TIMING + releases;
        } else if (this->stage_ > TIMING) {
            this->stage_--;
        }
        this->byte_at_ = now;
    }
    // How long until spacing ms have passed since the last byte
    uint32_t wait_ms(uint32_t spacing, uint32_t now) const
    {
        const uint32_t since = now - this->byte_at_;
        return this->stage_ >= TIMING && since < spacing ? spacing - since : 0;
    }
    // The status polled can still be the one from before the press: the state is the one asked for
    bool settling() const { return this->stage_ >= TIMING || this->press_ == QueuedPress::QUEUED; }
    // No status was published since the last byte: the first one after settling() needs no second poll
    bool unpublished() const { return this->stage_ != PUBLISHED; }
    void published() { this->stage_ = PUBLISHED; }
    // From loop(): ends the timing after the settle time, so the clock cannot come round to byte_at_ again
    void loop(uint32_t now)
    {
        if (this->stage_ == TIMING && now - this->byte_at_ >= BUTTON_SETTLE_TIMEOUT) {
            this->stage_ = SETTLED;
        }
    }

private:
    uint32_t byte_at_ { 0 }; // when the last byte went out, from TIMING on
    QueuedPress press_ { QueuedPress::NONE };
    static constexpr uint8_t PUBLISHED = 0; // a status was published since the last byte
    static constexpr uint8_t SETTLED = 1; // none yet, and the settle time is over
    static constexpr uint8_t TIMING = 2; // the settle time runs; above it, by the releases not sent yet
    uint8_t stage_ { PUBLISHED };
};

} // namespace esphome::ratgdo::secplus1

#endif // PROTOCOL_SECPLUSV1
