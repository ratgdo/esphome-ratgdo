// Builds the real hub_vehicle.cpp against a stub RATGDOComponent, so pytest can drive
// HubVehicle through ctypes.
#include "common.h"
#include "ratgdo.h"

#include <memory>

namespace esphome {
void test_log(char, const char *, const char *, ...) {}
}  // namespace esphome

namespace esphome::ratgdo {

LogLevel log_level = LOG_LEVEL_NORMAL;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

void log_no_room() {}
void publish_deferred(const void *, void (*)(const void *)) {}

}  // namespace esphome::ratgdo

namespace {

std::unique_ptr<esphome::ratgdo::RATGDOComponent> g_hub;

esphome::ratgdo::RATGDOComponent &hub() {
  if (!g_hub) {
    g_hub = std::make_unique<esphome::ratgdo::RATGDOComponent>();
  }
  return *g_hub;
}

}  // namespace

extern "C" {

void vehicle_reset() { g_hub = std::make_unique<esphome::ratgdo::RATGDOComponent>(); }

void vehicle_set_target(int16_t distance) { hub().set_target_distance_measurement(distance); }

void vehicle_distance(int16_t distance) { hub().feed_distance(distance); }

void vehicle_door(int state) {
  auto door_state = static_cast<esphome::ratgdo::DoorState>(state);
  hub().door_state = door_state;
  hub().door_changed(door_state);
}

void vehicle_obstruction(int state) {
  hub().obstruction_changed(static_cast<esphome::ratgdo::ObstructionState>(state));
}

void vehicle_advance(uint32_t ms) { hub().advance(ms); }

int vehicle_detected() { return *hub().vehicle_detected_state == esphome::ratgdo::VehicleDetectedState::YES ? 1 : 0; }

int vehicle_arriving() { return *hub().vehicle_arriving_state == esphome::ratgdo::VehicleArrivingState::YES ? 1 : 0; }

int vehicle_leaving() { return *hub().vehicle_leaving_state == esphome::ratgdo::VehicleLeavingState::YES ? 1 : 0; }

}  // extern "C"
