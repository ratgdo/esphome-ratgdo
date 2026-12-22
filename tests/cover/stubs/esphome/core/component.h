#pragma once
// Stand-in for ESPHome's component.h: the two hooks ratgdo_cover overrides.

namespace esphome {

class Component {
public:
    virtual ~Component() = default;
    virtual void setup() { }
    virtual void dump_config() { }
};

} // namespace esphome
