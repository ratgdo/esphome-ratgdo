
#ifdef PROTOCOL_DRYCONTACT

#include "dry_contact.h"
#include "common.h"
#include "esphome/core/application.h"
#include "esphome/core/gpio.h"
#include "esphome/core/log.h"
#include "ratgdo.h"

namespace esphome::ratgdo::dry_contact {

ESPHOME_LOG_TAG(TAG, "ratgdo_dry_contact");

void DryContact::setup(RATGDOComponent *ratgdo, InternalGPIOPin *, InternalGPIOPin *tx_pin) {
  this->ratgdo_ = ratgdo;
  this->tx_pin_ = tx_pin;
}

void DryContact::loop() { this->read_wall_button(App.get_loop_component_start_time()); }

void DryContact::dump_config() { ESP_LOGCONFIG(TAG, "  Protocol: dry contact"); }

void DryContact::sync() {
  // With an encoder the count shows the door
  if (!this->ratgdo_->encoder_sync()) {
    read_limits(*this->ratgdo_);
  }
}

}  // namespace esphome::ratgdo::dry_contact

// DryContact's door action and wall button handling (dry_contact_door.h) and BeamBreaks; they use TAG above
#define RATGDO_DRY_CONTACT_DOOR_IMPL
#include "dry_contact_door_impl.h"

namespace esphome::ratgdo::dry_contact {
template class DryContactDoor<DryContact>;
}  // namespace esphome::ratgdo::dry_contact

#endif  // PROTOCOL_DRYCONTACT
