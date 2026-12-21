#pragma once
// Stand-in for components/ratgdo/ratgdo.h: a hub that counts lock() and unlock() calls. The build
// places it next to a copy of lock/ratgdo_lock.h, whose "../ratgdo.h" then finds it.

namespace esphome::ratgdo {

struct RATGDOComponent {
    int locks { 0 };
    int unlocks { 0 };
    void lock() { this->locks++; }
    void unlock() { this->unlocks++; }
};

class RATGDOClient {
public:
    void set_parent(RATGDOComponent* parent) { this->parent_ = parent; }

protected:
    RATGDOComponent* parent_ { nullptr };
};

} // namespace esphome::ratgdo
