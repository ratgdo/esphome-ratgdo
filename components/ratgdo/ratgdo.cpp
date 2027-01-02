/************************************
 * Rage
 * Against
 * The
 * Garage
 * Door
 * Opener
 *
 * Copyright (C) 2022  Paul Wieland
 *
 * GNU GENERAL PUBLIC LICENSE
 ************************************/

#include "ratgdo.h"
#include "common.h"
#include "ratgdo_state.h"
#include "scheduler_ids.h"

#include "esphome/core/application.h"
#include "esphome/core/gpio.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

#include <utility>

namespace esphome::ratgdo {

LogLevel log_level = LOG_LEVEL_NORMAL;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

ESPHOME_LOG_TAG(TAG, "ratgdo");
static constexpr int SYNC_DELAY = 1000;
static constexpr uint32_t MOTION_CLEAR_MS = 3000;         // the opener reports motion, not its end
static constexpr uint32_t LIGHT_BUTTON_RELEASE_MS = 200;  // a wall control sends no release of its light button

using namespace scheduler_ids;

void RATGDOComponent::setup() {
  this->protocol_.setup(this, this->input_gdo_pin_, this->output_gdo_pin_);

  this->obstruction_input_.setup();

  // many things happening at startup, use some delay for sync
  this->set_timeout(SYNC_DELAY, [this] { this->sync(); });
  // One message; the first line follows the tag, so the picture starts below it. Each line starts with a space for the
  // log viewer
  ESP_LOGD(TAG, "https://paulwieland.github.io/ratgdo/\n"
                "  _____ _____ _____ _____ ____  _____ \n"
                " | __  |  _  |_   _|   __|    \\|     |\n"
                " |    -|     | | | |  |  |  |  |  |  |\n"
                " |__|__|__|__| |_| |_____|____/|_____|");

#ifdef RATGDO_USE_ENTITY_PUBLISHERS
  if (this->entity_setup_publisher_ != nullptr)
    this->entity_setup_publisher_();
#endif
}

void RATGDOComponent::loop() {
  const uint32_t now = App.get_loop_component_start_time();
  // Ahead of protocol_.loop(), which blocks while Security+ 2.0 sends a packet, about 23 ms on ESP8266 and
  // 3 ms on ESP32: the pulses counted meanwhile would not match the time up to now
  this->obstruction_input_.loop(now, *this);
  this->protocol_.loop();
  this->encoder_loop_(now);
  // In this order. What a door change sets first comes before door_state, for automations that read it on the change
  publish_changed(
#ifdef RATGDO_USE_ENCODER
      this->manually_operated_state,
#endif
      this->motor_state, this->opening_duration, this->closing_duration, this->door_state, this->light_state,
      this->lock_state, this->obstruction_state, this->door_action_delayed,
#ifdef RATGDO_USE_DISTANCE_SENSOR
      this->last_distance_measurement,
#endif
#ifdef RATGDO_USE_VEHICLE_SENSORS
      this->vehicle_detected_state, this->vehicle_arriving_state, this->vehicle_leaving_state,
#endif
#ifdef PROTOCOL_SECPLUSV2
      this->openings, this->paired_total, this->paired_remotes, this->paired_keypads, this->paired_wall_controls,
      this->paired_accessories, this->light_button_state, this->close_refused, this->learn_state, this->battery_state,
      this->ttc_limit, this->ttc_state, this->ttc_countdown, this->protocol_.rolling_code_counter(),
#endif
      this->button_state, this->motion_state);
}

void RATGDOComponent::sync_failed() {
#ifdef RATGDO_USE_ON_SYNC_FAILED
  if (this->on_sync_failed_ != nullptr) {
    std::exchange(this->on_sync_failed_, nullptr)();
  }
#endif
}

void RATGDOComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "Setting up RATGDO...");
  LOG_PIN("  Output GDO Pin: ", this->output_gdo_pin_);
  LOG_PIN("  Input GDO Pin: ", this->input_gdo_pin_);
  LOG_PIN("  Input Obstruction Pin: ", this->obstruction_input_.pin());
  this->protocol_.dump_config();
#ifdef RATGDO_USE_ENTITY_PUBLISHERS
  this->entity_dump_publisher_(TAG);  // never null: every entity that has a setup function logs its config too
#endif
}

void RATGDOComponent::on_shutdown() {
  // Another component can restart the board before this one's setup(), as factory_reset does.
  // This is is_ready() inline: the call takes more flash
  if ((this->get_component_state() & COMPONENT_STATE_MASK) != COMPONENT_STATE_CONSTRUCTION) {
    this->protocol_.on_shutdown(this->input_gdo_pin_, this->output_gdo_pin_);
  }
}

void log_state(const LogString *what, const LogString *state) {
  ESP_LOGD(TAG, "%s state=%s", LOG_STR_ARG(what), LOG_STR_ARG(state));
}

void RATGDOComponent::received(const LightState light_state) {
  if (*this->light_state == light_state) {
    return;  // Security+ 1.0 reports it on every wall panel poll
  }
  LOG_STATE("Light", LightState_to_string(light_state));
  this->light_state = light_state;
}

void RATGDOComponent::received(const LockState lock_state) {
  if (*this->lock_state == lock_state) {
    return;
  }
  LOG_STATE("Lock", LockState_to_string(lock_state));
  this->lock_state = lock_state;
}

void RATGDOComponent::received(const MotorState motor_state) {
  LOG_STATE("Motor", MotorState_to_string(motor_state));
  this->motor_state = motor_state;
}

void RATGDOComponent::received(const ButtonState button_state) {
  LOG_STATE("Button", ButtonState_to_string(button_state));
  this->button_state = button_state;
}

void RATGDOComponent::received(const MotionState motion_state) {
  LOG_STATE("Motion", MotionState_to_string(motion_state));
  this->motion_state = motion_state;
  // Always DETECTED: no opener reports that the motion is over
  this->set_timeout(TIMEOUT_CLEAR_MOTION, MOTION_CLEAR_MS, [this] { this->motion_state = MotionState::CLEAR; });
}

#ifdef RATGDO_USE_DISTANCE_SENSOR
void RATGDOComponent::set_distance_measurement(int16_t distance) {
  this->last_distance_measurement = distance;
  this->vehicle_distance_(distance);
}
#endif

void RATGDOComponent::sync() { this->protocol_.sync(); }

#ifndef PROTOCOL_DRYCONTACT
void RATGDOComponent::set_light(bool on) {
  this->light_state = light_for(on);
  this->protocol_.set_light(on);
}

// Lock functions
void RATGDOComponent::set_lock(bool locked) {
  this->lock_state = lock_for(locked);
  this->protocol_.set_lock(locked);
}
#endif  // PROTOCOL_DRYCONTACT

#ifdef PROTOCOL_SECPLUSV2
static LightState light_state_toggle(LightState state) {
  if (state == LightState::UNKNOWN) {
    return LightState::UNKNOWN;
  }
  return light_for(state == LightState::OFF);
}

void RATGDOComponent::received(const LightAction light_action) {
  ESP_LOGD(TAG, "Light cmd=%s state=%s", LOG_STR_ARG(LightAction_to_string(light_action)),
           LOG_STR_ARG(LightState_to_string(*this->light_state)));
  if (light_action == LightAction::OFF) {
    this->light_state = LightState::OFF;
  } else if (light_action == LightAction::ON) {
    this->light_state = LightState::ON;
  } else if (light_action == LightAction::TOGGLE) {
    this->light_state = light_state_toggle(*this->light_state);
    // Only the button of a wall control sends this; when it sees motion it sends a MOTION packet
    if constexpr (RATGDO_LIGHT_BUTTON_STATE_OBSERVED) {
      this->light_button_state = ButtonState::PRESSED;
      this->set_timeout(TIMEOUT_LIGHT_BUTTON_RELEASE, LIGHT_BUTTON_RELEASE_MS,
                        [this] { this->light_button_state = ButtonState::RELEASED; });
    }
  }
}
#endif  // PROTOCOL_SECPLUSV2

}  // namespace esphome::ratgdo
