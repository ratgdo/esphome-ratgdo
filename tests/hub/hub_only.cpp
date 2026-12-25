#include "firmware.h"

// What a wrong codegen would do
extern "C" {

// A subscriber for a value no entity shows
void subscribe_to_unobserved() {
  hub->set_motion_publisher([](esphome::ratgdo::MotionState) {});
}
// Two subscribers for one value
void subscribe_twice() {
  hub->set_opening_duration_publisher([](float) {});
  hub->set_opening_duration_publisher([](float) {});
}
}
