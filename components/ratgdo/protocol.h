#pragma once

#include "esphome/core/gpio.h"

#include "common.h"
#include "ratgdo_state.h"

namespace esphome::ratgdo {

class RATGDOComponent;

// The requests only Security+ 2.0 sends. The shared code and the button, switch and number entities
// make them on any protocol; on Security+ 1.0 and dry contact, which inherit these, they do nothing
struct NoSecplus2Requests {
    void query_status() { }
    void query_openings() { }
    void query_paired_devices() { }
    void query_paired_devices(PairedDevice kind) { }
    void clear_paired_devices(PairedDevice kind) { }
    void activate_learn() { }
    void inactivate_learn() { }
    void set_rolling_code_counter(uint32_t counter) { }
    void set_client_id(uint32_t client_id) { }
};

} // namespace esphome::ratgdo
