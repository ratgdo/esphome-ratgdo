#pragma once
// Stand-in for components/ratgdo/ratgdo.h: a hub that keeps the position restored to it. The build
// places it next to a copy of cover/, whose "../ratgdo.h" then finds it.
#include <functional>

#include "ratgdo_state.h"

namespace esphome::ratgdo {

struct RATGDOComponent {
    float restored { -1.0f };
    std::function<void(DoorState, float)> on_door_state;
    void door_position_restored(float position) { this->restored = position; }
    void subscribe_door_state(std::function<void(DoorState, float)> f) { this->on_door_state = f; }
    void door_stop() { }
    void door_toggle() { }
    void door_open() { }
    void door_close() { }
    void door_move_to_position(float) { }
};

class RATGDOClient {
public:
    void set_parent(RATGDOComponent* parent) { this->parent_ = parent; }

protected:
    RATGDOComponent* parent_ { nullptr };
};

} // namespace esphome::ratgdo
