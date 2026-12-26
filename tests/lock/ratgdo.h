#pragma once
// Stand-in for components/ratgdo/ratgdo.h: a hub that counts the set_lock() calls of each value. The build
// places it next to a copy of lock/ratgdo_lock.h, whose "../ratgdo.h" then finds it.

namespace esphome::ratgdo {

struct RATGDOComponent {
  int locks{0};
  int unlocks{0};
  void set_lock(bool locked) { (locked ? this->locks : this->unlocks)++; }
};

class RATGDOClient {
 public:
  void set_parent(RATGDOComponent *parent) { this->parent_ = parent; }

 protected:
  RATGDOComponent *parent_{nullptr};
};

}  // namespace esphome::ratgdo
