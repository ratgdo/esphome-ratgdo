#pragma once

#include "esphome/core/defines.h"
#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::ratgdo {

// The functions the generated main.cpp defines (cg.HubFunction with direct= in __init__.py), each only when an
// entity uses it. Entities add what they do with the value

// One per hub value (ObservingPublisher), called from the main loop: see observable.h
void publish_door_state(DoorState state);
void publish_obstruction_state(ObstructionState state);
void publish_light_state(LightState state);
void publish_lock_state(LockState state);
void publish_motor_state(MotorState state);
void publish_motion_state(MotionState state);
void publish_button_state(ButtonState state);
void publish_door_action_delayed(DoorActionDelayed state);
void publish_manually_operated_state(ManuallyOperatedState state);
void publish_opening_duration(float value);
void publish_closing_duration(float value);
void publish_distance(int16_t value);
#ifdef RATGDO_USE_VEHICLE_SENSORS
void publish_vehicle_detected_state(VehicleDetectedState state);
void publish_vehicle_arriving_state(VehicleArrivingState state);
void publish_vehicle_leaving_state(VehicleLeavingState state);
#endif

// Security+ 2.0
void publish_openings(uint16_t value);
void publish_paired_total(uint8_t value);
void publish_paired_remotes(uint8_t value);
void publish_paired_keypads(uint8_t value);
void publish_paired_wall_controls(uint8_t value);
void publish_paired_accessories(uint8_t value);
void publish_light_button_state(ButtonState state);
void publish_close_refused(CloseRefusedState state);
void publish_learn_state(LearnState state);
void publish_ttc_state(TtcState state);
void publish_ttc_limit(uint16_t value);
void publish_ttc_countdown(uint16_t value);
void publish_battery_state(BatteryState state);
void publish_rolling_code_counter(uint32_t value);

// Under RATGDO_USE_ENTITY_SETUP, from the hub's setup(): the first states of some entities
void setup_entities();
// Under RATGDO_USE_ENTITY_DUMP, from the hub's dump_config(): the config of the entities
void dump_entities(const char *log_tag);

}  // namespace esphome::ratgdo
