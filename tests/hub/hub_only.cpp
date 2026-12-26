#include "firmware.h"

// What a wrong codegen would do
extern "C" {

// A subscriber for a value no entity shows
void subscribe_to_unobserved() {
  hub->set_motion_state_publisher([](esphome::ratgdo::MotionState) {});
}
// Two subscribers for one value
void subscribe_twice() {
  hub->set_opening_duration_publisher([](float) {});
  hub->set_opening_duration_publisher([](float) {});
}
// A restart, from another component's setup(), before a hub's own setup()
void shut_down_before_setup() {
  static esphome::ratgdo::RATGDOComponent not_set_up;
  not_set_up.on_shutdown();
}
}
