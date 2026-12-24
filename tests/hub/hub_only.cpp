#include "firmware.h"

// What a wrong codegen would do: a subscriber for a value no entity shows
extern "C" void subscribe_to_unobserved() {
  hub->set_motion_publisher([](esphome::ratgdo::MotionState) {});
}
