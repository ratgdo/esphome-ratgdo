#include "firmware.h"

// What a wrong codegen would do: a subscriber for a value no entity shows
extern "C" {

void subscribe_to_unobserved() {
  hub->set_motion_publisher([](esphome::ratgdo::MotionState) {});
}
// and a second one for a value that has one
void subscribe_twice() {
  hub->set_opening_duration_publisher([](float) {});
  hub->set_opening_duration_publisher([](float) {});
}
}
