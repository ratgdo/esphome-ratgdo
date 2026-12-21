#pragma once

#include "esphome/core/gpio.h"

#include "common.h"
#include "ratgdo_state.h"

namespace esphome::ratgdo {

class RATGDOComponent;

} // namespace esphome::ratgdo

namespace esphome::ratgdo::protocol {

struct SetRollingCodeCounter {
    uint32_t counter;
};
struct GetRollingCodeCounter {
};
struct SetClientID {
    uint64_t client_id;
};
struct QueryStatus {
};
struct QueryOpenings {
};
struct ActivateLearn {
};
struct InactivateLearn {
};
struct QueryPairedDevices {
    PairedDevice kind;
};
struct QueryPairedDevicesAll {
};
struct ClearPairedDevices {
    PairedDevice kind;
};
struct TtcHold {
    bool hold;
};
struct TtcSetLimit {
    uint8_t option; // the "Auto close time" select's index
};

// a poor man's sum-type, because C++
SUM_TYPE(Args,
    (SetRollingCodeCounter, set_rolling_code_counter),
    (GetRollingCodeCounter, get_rolling_code_counter),
    (SetClientID, set_client_id),
    (QueryStatus, query_status),
    (QueryOpenings, query_openings),
    (ActivateLearn, activate_learn),
    (InactivateLearn, inactivate_learn),
    (QueryPairedDevices, query_paired_devices),
    (QueryPairedDevicesAll, query_paired_devices_all),
    (ClearPairedDevices, clear_paired_devices),
    (TtcHold, ttc_hold),
    (TtcSetLimit, ttc_set_limit), )

struct RollingCodeCounter {
    single_observable<uint32_t>* value;
};

SUM_TYPE(Result,
    (RollingCodeCounter, rolling_code_counter), )

} // namespace esphome::ratgdo::protocol
