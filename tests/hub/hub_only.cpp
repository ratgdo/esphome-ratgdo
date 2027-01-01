#include "firmware.h"

// What a wrong codegen would do
extern "C" {

// A restart, from another component's setup(), before a hub's own setup()
void shut_down_before_setup() {
  static esphome::ratgdo::RATGDOComponent not_set_up;
  not_set_up.on_shutdown();
}
}
