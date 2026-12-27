// Builds the real cover/ratgdo_cover.cpp against a stub cover::Cover and hub, so pytest can run
// RATGDOCover::setup() through ctypes. Each call to cover_boot() is a restart.
#include "cover/ratgdo_cover.cpp"

#include <memory>

using esphome::ratgdo::DoorState;
using esphome::ratgdo::RATGDOComponent;
using esphome::ratgdo::RATGDOCover;

namespace {

RATGDOComponent g_hub;
std::unique_ptr<RATGDOCover> g_cover;

void boot(esphome::optional<esphome::cover::CoverRestoreState> saved) {
  g_hub = RATGDOComponent{};
  g_cover = std::make_unique<RATGDOCover>();
  g_cover->set_parent(&g_hub);
  g_cover->saved = saved;
  g_cover->setup();
}

}  // namespace

extern "C" {

void cover_boot(float position) { boot(esphome::cover::CoverRestoreState{position, 0.0f}); }
void cover_boot_unsaved() { boot({}); }
void cover_door_state(int state, float position) {
  g_hub.door_position = position;
  g_cover->on_door_state(static_cast<DoorState>(state));
}
float cover_position() { return g_cover->position; }
float cover_saved() { return g_cover->saved_position(); }
float cover_hub_restored() { return g_hub.restored; }
int cover_operation() { return static_cast<int>(g_cover->current_operation); }
int cover_publishes() { return g_cover->publishes; }

}  // extern "C"
