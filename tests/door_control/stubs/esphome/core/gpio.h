#pragma once
// Stand-in for esphome/core/gpio.h: an input pin whose level the test sets, which runs the
// interrupts attached to it on each change.
#include <cstdint>

namespace esphome {

namespace gpio {
    enum InterruptType : uint8_t { INTERRUPT_ANY_EDGE = 3 };
} // namespace gpio

class InternalGPIOPin;

class ISRInternalGPIOPin {
public:
    ISRInternalGPIOPin() = default;
    explicit ISRInternalGPIOPin(InternalGPIOPin* pin)
        : pin_(pin)
    {
    }
    bool digital_read();

private:
    InternalGPIOPin* pin_ { nullptr };
};

class InternalGPIOPin {
public:
    void setup() { }
    bool digital_read() { return this->level_; }
    ISRInternalGPIOPin to_isr() { return ISRInternalGPIOPin(this); }
    template <typename T>
    void attach_interrupt(void (*isr)(T*), T* arg, gpio::InterruptType)
    {
        this->isr_ = reinterpret_cast<void (*)(void*)>(isr);
        this->arg_ = arg;
    }
    // The level changes without an interrupt: before one is attached, or an edge too fast to see
    void set_level(bool level) { this->level_ = level; }
    void interrupt()
    {
        if (this->isr_ != nullptr) {
            this->isr_(this->arg_);
        }
    }

private:
    bool level_ { false };
    void (*isr_)(void*) { nullptr };
    void* arg_ { nullptr };
};

inline bool ISRInternalGPIOPin::digital_read() { return this->pin_->digital_read(); }

} // namespace esphome
