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

#include "esphome/core/application.h"
#include "esphome/core/gpio.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "esphome/core/preferences.h"

namespace esphome::ratgdo {

LogLevel log_level = LOG_LEVEL_NORMAL;

using namespace protocol;

ESPHOME_LOG_TAG(TAG, "ratgdo");
static constexpr int SYNC_DELAY = 1000;
// Door state updates arrive over UART every ~200-400ms during movement.
// 2 seconds gives ample margin for slow openers while still expiring
// stale callbacks before a user could reasonably trigger an unrelated
// door state change.
static constexpr uint32_t DOOR_STATE_CALLBACK_TIMEOUT = 2000;

// Grace period for the opener to broadcast a state change after the encoder detects movement.
// If movement continues without an opener update beyond this threshold, it is attributed to manual operation.
static constexpr uint32_t PROTOCOL_STALE_MS = 500;

using namespace scheduler_ids;

void log_subscriber_overflow(const LogString* observable_name, uint32_t max)
{
    ESP_LOGE(TAG, "Too many subscribers for %s (max %d)",
        LOG_STR_ARG(observable_name), (int)max);
}

#ifdef RATGDO_USE_VEHICLE_SENSORS
static constexpr int CLEAR_PRESENCE = 60000; // how long to keep arriving/leaving active
static constexpr int PRESENCE_DETECT_WINDOW = 300000; // how long to calculate presence after door state change
static constexpr int PRESENCE_DETECT_WINDOW_AFTER_CLOSE = 15000; // how long to keep presence window active after door reaches closed

// increasing these values increases reliability but also increases detection
// time
static constexpr int PRESENCE_DETECTION_ON_THRESHOLD = 5; // Minimum percentage of valid bitset::in_range samples required to
                                                          // detect vehicle
static constexpr int PRESENCE_DETECTION_OFF_DEBOUNCE = 2; // The number of consecutive bitset::in_range iterations that must be 0
                                                          // before clearing vehicle detected state
#endif

#ifdef RATGDO_USE_ENCODER

// Wait after the last encoder step before the door is declared stopped: twice the door's step gap,
// within these bounds
static constexpr uint32_t ENC_STOPPED_WATCHDOG_MIN_MS = 2000;
static constexpr uint32_t ENC_STOPPED_WATCHDOG_MAX_MS = 10000;
// Step gaps inside a move are below the cap and are stored as uint16_t
static_assert(ENC_STOPPED_WATCHDOG_MAX_MS <= UINT16_MAX, "encoder step gaps must fit in uint16_t");

static constexpr int8_t ENC_DIRECTION_CHANGE_THRESHOLD = 3; // Number of consecutive ISR pulses in the opposite direction
                                                            // required to confirm a real direction reversal mid-travel.
#endif

void RATGDOComponent::setup()
{
#if !defined(USE_ESP8266) || defined(PROTOCOL_DRYCONTACT)
    // On ESP8266 the uart: block already set these pins up for Security+
    this->output_gdo_pin_->setup();
    this->output_gdo_pin_->pin_mode(gpio::FLAG_OUTPUT);

    this->input_gdo_pin_->setup();
    this->input_gdo_pin_->pin_mode(gpio::FLAG_INPUT | gpio::FLAG_PULLUP);
#endif

    this->input_obst_pin_->setup();
#ifdef USE_ESP32
    this->input_obst_pin_->pin_mode(gpio::FLAG_INPUT | gpio::FLAG_PULLUP);
#else
    this->input_obst_pin_->pin_mode(gpio::FLAG_INPUT);
#endif
    this->input_obst_pin_->attach_interrupt(RATGDOStore::isr_obstruction,
        &this->isr_store_,
        gpio::INTERRUPT_FALLING_EDGE);

    this->protocol_.setup(this, &App.scheduler, this->input_gdo_pin_,
        this->output_gdo_pin_);

#ifdef RATGDO_USE_ENCODER
    if (encoder_sensor_ != nullptr && enc_pin_a_ != nullptr) {
        enc_pin_a_->setup();
        enc_pin_b_->setup();
        isr_store_.enc_pin_a = enc_pin_a_->to_isr();
        isr_store_.enc_pin_b = enc_pin_b_->to_isr();
        enc_pin_a_->attach_interrupt(RATGDOStore::isr_encoder, &isr_store_, gpio::INTERRUPT_ANY_EDGE);
        enc_pin_b_->attach_interrupt(RATGDOStore::isr_encoder, &isr_store_, gpio::INTERRUPT_ANY_EDGE);
        // Initialise prev_state from the actual pin levels so the first ISR fire
        // gets a valid transition rather than always-from-00.
        bool pa = enc_pin_a_->digital_read();
        bool pb = enc_pin_b_->digital_read();
        {
            InterruptLock lock;
            isr_store_.enc_prev_state = (static_cast<uint8_t>(pa) << 1) | static_cast<uint8_t>(pb);
            isr_store_.enc_delta = 0;
        }
    }
#endif

    // many things happening at startup, use some delay for sync
    this->set_timeout(SYNC_DELAY, [this] { this->sync(); });
    ESP_LOGD(TAG, " _____ _____ _____ _____ ____  _____ ");
    ESP_LOGD(TAG, "| __  |  _  |_   _|   __|    \\|     |");
    ESP_LOGD(TAG, "|    -|     | | | |  |  |  |  |  |  |");
    ESP_LOGD(TAG, "|__|__|__|__| |_| |_____|____/|_____|");
    ESP_LOGD(TAG, "https://paulwieland.github.io/ratgdo/");

    this->subscribe_door_state([this](DoorState state, float position) {
#ifdef RATGDO_USE_VEHICLE_SENSORS
        if (this->last_door_state_for_presence_ != DoorState::UNKNOWN && state != DoorState::CLOSED && !this->flags_.presence_detect_window_active) {
            this->flags_.presence_detect_window_active = true;
            this->set_timeout(
                TIMEOUT_PRESENCE_DETECT_WINDOW, PRESENCE_DETECT_WINDOW,
                [this] { this->flags_.presence_detect_window_active = false; });
        }

        if (state == DoorState::CLOSED) {
            this->set_timeout(
                TIMEOUT_PRESENCE_DETECT_WINDOW, PRESENCE_DETECT_WINDOW_AFTER_CLOSE,
                [this] { this->flags_.presence_detect_window_active = false; });
        }

        this->last_door_state_for_presence_ = state;
#endif
    });

#ifdef RATGDO_USE_ENTITY_PUBLISHERS
    if (this->entity_setup_publisher_ != nullptr)
        this->entity_setup_publisher_();
#endif
}

void RATGDOComponent::loop()
{
    // obstruction_loop() must run before protocol_.loop() because it uses
    // App.get_loop_component_start_time() and protocol_.loop() may block
    // for up to 1.3ms (secplus2 transmit collision wait), which would make
    // the cached timestamp stale.
    this->obstruction_loop();
    this->protocol_.loop();

#ifdef RATGDO_USE_ENCODER
    if (encoder_sensor_ != nullptr) {
        // debounce encoder signals
        static uint32_t last_enc_drain_ms = 0;
        uint32_t now_ms = millis();
        if (now_ms - last_enc_drain_ms >= 100) {
            last_enc_drain_ms = now_ms;
            int16_t delta;
            {
                InterruptLock lock;
                delta = isr_store_.enc_delta;
                isr_store_.enc_delta = 0;
            }
            if (delta != 0)
                on_encoder_update(enc_last_ + delta, now_ms);
        }
    }
#endif
}

void RATGDOComponent::dump_config()
{
    ESP_LOGCONFIG(TAG, "Setting up RATGDO...");
    LOG_PIN("  Output GDO Pin: ", this->output_gdo_pin_);
    LOG_PIN("  Input GDO Pin: ", this->input_gdo_pin_);
    LOG_PIN("  Input Obstruction Pin: ", this->input_obst_pin_);
    this->protocol_.dump_config();
#ifdef RATGDO_USE_ENTITY_PUBLISHERS
    if (this->entity_dump_publisher_ != nullptr)
        this->entity_dump_publisher_(TAG);
#endif
}

void RATGDOComponent::on_shutdown()
{
    this->protocol_.on_shutdown();
}

void RATGDOComponent::received(const DoorState door_state)
{
#if defined(RATGDO_USE_ENCODER) && !defined(PROTOCOL_DRYCONTACT)
    bool protocol_state_changed = false;
    if (this->protocol_door_state_ != door_state) {
        protocol_state_changed = true;
        this->protocol_door_state_ = door_state;
    }

    if (protocol_state_changed || door_state == DoorState::OPENING || door_state == DoorState::CLOSING || door_state == this->encoder_door_state_) {
        this->encoder_motion_onset_ms_ = 0; // Protocol caught up, clear any pending manual operation trip
        if (*this->manually_operated_state != ManuallyOperatedState::NO) {
            this->manually_operated_state = ManuallyOperatedState::NO;
        }
    } else {
        if (*this->manually_operated_state == ManuallyOperatedState::YES) {
            ESP_LOGW(TAG, "Dropping protocol state %s due to latched manual operation", LOG_STR_ARG(DoorState_to_string(door_state)));
            return;
        }
    }
#endif

    this->set_resolved_door_state(door_state);
}

#ifdef RATGDO_USE_ENCODER
void RATGDOComponent::encoder_received(const DoorState door_state)
{
#ifdef PROTOCOL_DRYCONTACT
    // Dry contact encoder builds have no limit switches, so the encoder is the only source of door
    // state; the protocol state is only what sync() derived from it at boot. Arbitrating against it
    // dropped a CLOSED or OPEN when no move had latched manual operation yet (short moves, or the
    // moves after a calibration reset), leaving the door shown OPEN at its closed end. Motion is
    // still only reported after PROTOCOL_STALE_MS, so a one-step wobble at a limit is not OPENING.
    if (door_state == DoorState::OPENING || door_state == DoorState::CLOSING) {
        if (this->encoder_motion_onset_ms_ == 0) {
            this->encoder_motion_onset_ms_ = millis();
        } else if (millis() - this->encoder_motion_onset_ms_ > PROTOCOL_STALE_MS) {
            this->set_resolved_door_state(door_state);
        }
        return;
    }
    this->encoder_motion_onset_ms_ = 0;
    this->set_resolved_door_state(door_state);
#else
    this->encoder_door_state_ = door_state;

    auto proto_state = this->protocol_door_state_;

    if (proto_state == DoorState::UNKNOWN) {
        this->set_resolved_door_state(door_state);
        return;
    }

    if ((door_state == DoorState::OPENING || door_state == DoorState::CLOSING) && (proto_state == DoorState::OPEN || proto_state == DoorState::CLOSED || proto_state == DoorState::STOPPED)) {
        if (this->encoder_motion_onset_ms_ == 0) {
            this->encoder_motion_onset_ms_ = millis();
        } else if (millis() - this->encoder_motion_onset_ms_ > PROTOCOL_STALE_MS) {
            if (*this->manually_operated_state != ManuallyOperatedState::YES) {
                this->manually_operated_state = ManuallyOperatedState::YES;
            }
            this->set_resolved_door_state(door_state);
        }
    } else {
        this->encoder_motion_onset_ms_ = 0;
        if (door_state == DoorState::STOPPED || door_state == DoorState::OPEN || door_state == DoorState::CLOSED) {
            if (*this->manually_operated_state == ManuallyOperatedState::YES) {
                this->set_resolved_door_state(door_state);
            }
        }
    }
#endif
}
#endif

void RATGDOComponent::set_resolved_door_state(const DoorState door_state)
{
    auto prev_door_state = *this->door_state;

    if (prev_door_state == door_state) {
        return;
    }

    ESP_LOGD(TAG, "Door state=%s", LOG_STR_ARG(DoorState_to_string(door_state)));
#if defined(PROTOCOL_DRYCONTACT) && defined(RATGDO_USE_ENCODER)
    // A stopped or end state answers an outstanding STOP. A change of direction does not: a
    // coasting step can confirm a reversal that began before the STOP (see on_encoder_update())
    if (door_state != DoorState::OPENING && door_state != DoorState::CLOSING) {
        this->enc_stop_sent_ms_ = 0;
    }
#endif

#ifdef RATGDO_USE_ENCODER
    // Auto-calibration logic
#ifndef PROTOCOL_DRYCONTACT
    if (encoder_sensor_ != nullptr) {
        if (door_state == DoorState::OPENING || door_state == DoorState::CLOSING) {
            // The latched direction outlives a move by up to the stopped watchdog; only trust it
            // when the encoder stepped within the 2 s it used to be and the latest step agrees with
            // it, so a new move or a reversal in progress is not compared with the old direction
            if (enc_travel_dir_ != 0 && enc_last_dir_ == enc_travel_dir_
                && millis() - enc_last_step_ms_ < ENC_STOPPED_WATCHDOG_MIN_MS) {
                bool enc_is_opening = (enc_travel_dir_ > 0) ? !flags_.reverse_encoder : flags_.reverse_encoder;
                bool proto_is_opening = (door_state == DoorState::OPENING);
                if (enc_is_opening != proto_is_opening) {
                    flags_.reverse_encoder = !flags_.reverse_encoder;
                    ESP_LOGI(TAG, "Auto-calibrated encoder direction: reverse_encoder=%d", flags_.reverse_encoder);

                    if (this->encoder_door_state_ == DoorState::OPENING)
                        this->encoder_door_state_ = DoorState::CLOSING;
                    else if (this->encoder_door_state_ == DoorState::CLOSING)
                        this->encoder_door_state_ = DoorState::OPENING;
                }
            }
        }
    }
#endif // PROTOCOL_DRYCONTACT
#endif

#if defined(PROTOCOL_DRYCONTACT) && defined(RATGDO_USE_ENCODER)
    // Without limit switches OPEN and CLOSED are reported when the encoder stopped watchdog fires,
    // seconds after the door arrived, and OPENING and CLOSING after the motion debounce; time the
    // travel from the first encoder step of the move to the last instead
    const uint32_t started_ms = this->encoder_motion_onset_ms_ != 0 ? this->encoder_motion_onset_ms_ : millis();
    const uint32_t arrived_ms = this->enc_last_step_ms_ != 0 ? this->enc_last_step_ms_ : millis();
#else
    const uint32_t started_ms = millis();
    const uint32_t arrived_ms = started_ms;
#endif
    // opening duration calibration
    if (*this->opening_duration == 0) {
        if (door_state == DoorState::OPENING && prev_door_state == DoorState::CLOSED) {
            this->start_opening = started_ms;
        }
        if (door_state == DoorState::OPEN && prev_door_state == DoorState::OPENING && this->start_opening > 0) {
            auto duration = (arrived_ms - this->start_opening) / 1000;
            this->set_opening_duration(round(duration * 10) / 10);
        }
        if (door_state == DoorState::STOPPED) {
            this->start_opening = -1;
        }
    }
    // closing duration calibration
    if (*this->closing_duration == 0) {
        if (door_state == DoorState::CLOSING && prev_door_state == DoorState::OPEN) {
            this->start_closing = started_ms;
        }
        if (door_state == DoorState::CLOSED && prev_door_state == DoorState::CLOSING && this->start_closing > 0) {
            auto duration = (arrived_ms - this->start_closing) / 1000;
            this->set_closing_duration(round(duration * 10) / 10);
        }
        if (door_state == DoorState::STOPPED) {
            this->start_closing = -1;
        }
    }

    if (door_state == DoorState::OPENING) {
        // door started opening
        if (prev_door_state == DoorState::CLOSING) {
            this->door_position_update();
            this->cancel_position_sync_callbacks();
            this->door_move_delta = DOOR_DELTA_UNKNOWN;
        }
        this->door_start_moving = millis();
        this->door_start_position = *this->door_position;
        if (this->door_move_delta == DOOR_DELTA_UNKNOWN) {
            this->door_move_delta = 1.0 - this->door_start_position;
        }
        if (*this->opening_duration != 0) {
#ifdef RATGDO_USE_ENCODER
            if (encoder_sensor_ == nullptr)
#endif
                this->schedule_door_position_sync();
        }
    } else if (door_state == DoorState::CLOSING) {
        // door started closing
        if (prev_door_state == DoorState::OPENING) {
            this->door_position_update();
            this->cancel_position_sync_callbacks();
            this->door_move_delta = DOOR_DELTA_UNKNOWN;
        }
        this->door_start_moving = millis();
        this->door_start_position = *this->door_position;
        if (this->door_move_delta == DOOR_DELTA_UNKNOWN) {
            this->door_move_delta = 0.0 - this->door_start_position;
        }
        if (*this->closing_duration != 0) {
#ifdef RATGDO_USE_ENCODER
            if (encoder_sensor_ == nullptr)
#endif
                this->schedule_door_position_sync();
        }
    } else if (door_state == DoorState::STOPPED) {
#ifdef RATGDO_USE_ENCODER
        if (encoder_sensor_ == nullptr)
#endif
            this->door_position_update();
        if (*this->door_position == DOOR_POSITION_UNKNOWN) {
            this->door_position = 0.5; // best guess
        }
        this->cancel_position_sync_callbacks();
        this->cancel_timeout(TIMEOUT_DOOR_QUERY_STATE);
#ifdef RATGDO_USE_ENCODER
        enc_intended_dir_ = 0; // intent expires when door comes to rest
#endif
    } else if (door_state == DoorState::OPEN) {
        this->door_position = 1.0;
        this->cancel_position_sync_callbacks();
#ifdef RATGDO_USE_ENCODER
        enc_intended_dir_ = 0; // open intent satisfied
#endif
    } else if (door_state == DoorState::CLOSED) {
        this->door_position = 0.0;
        this->cancel_position_sync_callbacks();
#ifdef RATGDO_USE_ENCODER
        enc_intended_dir_ = 0; // close intent satisfied
#endif
    }

    if (door_state == DoorState::OPEN || door_state == DoorState::CLOSED || door_state == DoorState::STOPPED) {
        this->motor_state = MotorState::OFF;
    }

    if (door_state == DoorState::CLOSED && door_state != prev_door_state) {
        this->query_openings();
    }

    this->door_state = door_state;
    this->on_door_state_.trigger(door_state);
}

void RATGDOComponent::received(const LearnState learn_state)
{
    ESP_LOGD(TAG, "Learn state=%s",
        LOG_STR_ARG(LearnState_to_string(learn_state)));

    if (*this->learn_state == learn_state) {
        return;
    }

    if (learn_state == LearnState::INACTIVE) {
        this->query_paired_devices();
    }

    this->learn_state = learn_state;
}

void RATGDOComponent::received(const LightState light_state)
{
    ESP_LOGD(TAG, "Light state=%s",
        LOG_STR_ARG(LightState_to_string(light_state)));
    this->light_state = light_state;
}

void RATGDOComponent::received(const LockState lock_state)
{
    ESP_LOGD(TAG, "Lock state=%s", LOG_STR_ARG(LockState_to_string(lock_state)));
    this->lock_state = lock_state;
}

void RATGDOComponent::received(const ObstructionState obstruction_state)
{
    if (!this->flags_.obstruction_sensor_detected) {
        ESP_LOGD(TAG, "Obstruction: state=%s",
            LOG_STR_ARG(ObstructionState_to_string(obstruction_state)));

        this->obstruction_state = obstruction_state;
        // This isn't very fast to update, but its still better
        // than nothing in the case the obstruction sensor is not
        // wired up.
    }
}

void RATGDOComponent::received(const MotorState motor_state)
{
    ESP_LOGD(TAG, "Motor: state=%s",
        LOG_STR_ARG(MotorState_to_string(motor_state)));
    this->motor_state = motor_state;
}

void RATGDOComponent::received(const ButtonState button_state)
{
    ESP_LOGD(TAG, "Button state=%s",
        LOG_STR_ARG(ButtonState_to_string(button_state)));
    this->button_state = button_state;
}

void RATGDOComponent::received(const MotionState motion_state)
{
    ESP_LOGD(TAG, "Motion: %s",
        LOG_STR_ARG(MotionState_to_string(motion_state)));
    this->motion_state = motion_state;
    if (motion_state == MotionState::DETECTED) {
        this->set_timeout(TIMEOUT_CLEAR_MOTION, 3000,
            [this] { this->motion_state = MotionState::CLEAR; });
        if (*this->light_state == LightState::OFF) {
            this->query_status();
        }
    }
}

void RATGDOComponent::received(const LightAction light_action)
{
    ESP_LOGD(TAG, "Light cmd=%s state=%s",
        LOG_STR_ARG(LightAction_to_string(light_action)),
        LOG_STR_ARG(LightState_to_string(*this->light_state)));
    if (light_action == LightAction::OFF) {
        this->light_state = LightState::OFF;
    } else if (light_action == LightAction::ON) {
        this->light_state = LightState::ON;
    } else if (light_action == LightAction::TOGGLE) {
        this->light_state = light_state_toggle(*this->light_state);
    }
}

void RATGDOComponent::received(const Openings openings)
{
    if (openings.flag == 0 || *this->openings != 0) {
        this->openings = openings.count;
        ESP_LOGD(TAG, "Openings: %d", *this->openings);
    } else {
        ESP_LOGD(TAG, "Ignoring openings, not from our request");
    }
}

void RATGDOComponent::received(const PairedDeviceCount pdc)
{
    ESP_LOGD(TAG, "Paired device count, kind=%s count=%d",
        LOG_STR_ARG(PairedDevice_to_string(pdc.kind)), pdc.count);

    if (pdc.kind == PairedDevice::ALL) {
        this->paired_total = pdc.count;
    } else if (pdc.kind == PairedDevice::REMOTE) {
        this->paired_remotes = pdc.count;
    } else if (pdc.kind == PairedDevice::KEYPAD) {
        this->paired_keypads = pdc.count;
    } else if (pdc.kind == PairedDevice::WALL_CONTROL) {
        this->paired_wall_controls = pdc.count;
    } else if (pdc.kind == PairedDevice::ACCESSORY) {
        this->paired_accessories = pdc.count;
    }
}

void RATGDOComponent::received(const TimeToClose ttc)
{
    ESP_LOGD(TAG, "Time to close (TTC): %ds", ttc.seconds);
}

void RATGDOComponent::received(const BatteryState battery_state)
{
    ESP_LOGD(TAG, "Battery state=%s",
        LOG_STR_ARG(BatteryState_to_string(battery_state)));
}

void RATGDOComponent::schedule_door_position_sync(float update_period)
{
    ESP_LOG1(
        TAG,
        "Position sync: delta %f, start %f at %lu",
        this->door_move_delta, this->door_start_position,
        this->door_start_moving);
    auto duration = this->door_move_delta > 0 ? *this->opening_duration
                                              : *this->closing_duration;
    if (duration == 0) {
        return;
    }
    this->position_sync_remaining_ = std::max(static_cast<uint16_t>(1000 * duration / update_period),
        static_cast<uint16_t>(1));
    set_interval(INTERVAL_POSITION_SYNC, static_cast<uint32_t>(update_period),
        [this]() {
            this->door_position_update();
            if (--this->position_sync_remaining_ == 0) {
                cancel_interval(INTERVAL_POSITION_SYNC);
            }
        });
}

void RATGDOComponent::door_position_update()
{
    if (this->door_start_moving == 0 || this->door_start_position == DOOR_POSITION_UNKNOWN || this->door_move_delta == DOOR_DELTA_UNKNOWN) {
        return;
    }
    auto now = millis();
    auto duration = this->door_move_delta > 0 ? *this->opening_duration
                                              : -*this->closing_duration;
    if (duration == 0) {
        return;
    }
    auto position = this->door_start_position + (now - this->door_start_moving) / (1000 * duration);
    ESP_LOG1(TAG, "Position update: %f", position);
    this->door_position = clamp(position, 0.0f, 1.0f);
}

void RATGDOComponent::set_opening_duration(float duration)
{
    ESP_LOGD(TAG, "Set opening duration: %.1fs", duration);
    this->opening_duration = duration;
}

void RATGDOComponent::set_closing_duration(float duration)
{
    ESP_LOGD(TAG, "Set closing duration: %.1fs", duration);
    this->closing_duration = duration;
}

#ifdef RATGDO_USE_DISTANCE_SENSOR
void RATGDOComponent::set_target_distance_measurement(int16_t distance)
{
    this->target_distance_measurement = distance;
}

void RATGDOComponent::set_distance_measurement(int16_t distance)
{
    this->last_distance_measurement = distance;

#ifdef RATGDO_USE_VEHICLE_SENSORS
    this->in_range <<= 1;
    this->in_range.set(0, distance <= *this->target_distance_measurement);
    this->calculate_presence();
#endif
}
#endif

#ifdef RATGDO_USE_VEHICLE_SENSORS
void RATGDOComponent::calculate_presence()
{
    int percent = this->in_range.count() * 100 / this->in_range.size();

    if (percent >= PRESENCE_DETECTION_ON_THRESHOLD)
        this->vehicle_detected_state = VehicleDetectedState::YES;

    if (percent == 0 && *this->vehicle_detected_state == VehicleDetectedState::YES) {
        this->presence_off_counter_++;
        ESP_LOG_DISTANCE(TAG, "Off counter: %d", this->presence_off_counter_);

        if (this->presence_off_counter_ / this->in_range.size() >= PRESENCE_DETECTION_OFF_DEBOUNCE) {
            this->presence_off_counter_ = 0;
            this->vehicle_detected_state = VehicleDetectedState::NO;
        }
    }

    if (percent != this->last_presence_percent_) {
        ESP_LOG_DISTANCE(TAG, "pct_in_range: %d (%zu/%zu)", percent, this->in_range.count(), this->in_range.size());
        this->last_presence_percent_ = percent;
        this->presence_off_counter_ = 0;
    }
}
#endif

#ifdef RATGDO_USE_VEHICLE_SENSORS
void RATGDOComponent::presence_change(bool sensor_value)
{
    ESP_LOG1(TAG, "Presence change: detected=%d window_active=%d", sensor_value, this->flags_.presence_detect_window_active);
    if (this->flags_.presence_detect_window_active) {
        // Arriving and leaving are mutually exclusive — each branch clears the
        // other state. Sharing TIMEOUT_CLEAR_PRESENCE ensures that switching from
        // arriving to leaving (or vice versa) cancels the previous clear timeout,
        // which is correct since the previous state was already cleared above.
        if (sensor_value) {
            this->vehicle_arriving_state = VehicleArrivingState::YES;
            this->vehicle_leaving_state = VehicleLeavingState::NO;
            this->set_timeout(TIMEOUT_CLEAR_PRESENCE, CLEAR_PRESENCE, [this] {
                this->vehicle_arriving_state = VehicleArrivingState::NO;
            });
        } else {
            this->vehicle_arriving_state = VehicleArrivingState::NO;
            this->vehicle_leaving_state = VehicleLeavingState::YES;
            this->set_timeout(TIMEOUT_CLEAR_PRESENCE, CLEAR_PRESENCE, [this] {
                this->vehicle_leaving_state = VehicleLeavingState::NO;
            });
        }
        // if the door is closed, clear the presence detect window since a vehicle
        // can't be arriving or leaving with the door shut
        if (*this->door_state == DoorState::CLOSED) {
            this->flags_.presence_detect_window_active = false;
            this->cancel_timeout(TIMEOUT_PRESENCE_DETECT_WINDOW);
        }
    }
}
#endif

/*************************** OBSTRUCTION DETECTION ***************************/

void RATGDOComponent::obstruction_loop()
{
    // Safe to use cached loop timestamp here because obstruction_loop()
    // runs before protocol_.loop() which contains the 1.3ms blocking
    // transmit in secplus2. The 50ms CHECK_PERIOD has ample margin.
    const uint32_t current_millis = App.get_loop_component_start_time();
    static uint32_t last_millis = 0;
    static uint32_t last_asleep = 0;

    // the obstruction sensor has 3 states: clear (HIGH with LOW pulse every 7ms),
    // obstructed (HIGH), asleep (LOW) the transitions between awake and asleep
    // are tricky because the voltage drops slowly when falling asleep and is high
    // without pulses when waking up

    // If at least 3 low pulses are counted within 50ms, the door is awake, not
    // obstructed and we don't have to check anything else

    constexpr uint32_t CHECK_PERIOD = 50;
    constexpr uint32_t PULSES_LOWER_LIMIT = 3;

    if (current_millis - last_millis > CHECK_PERIOD) {
        // ESP_LOGD(TAG, "%ld: Obstruction count: %d, expected: %d, since asleep:
        // %ld",
        //     current_millis, this->isr_store_.obstruction_low_count,
        //     PULSES_LOWER_LIMIT, current_millis - last_asleep
        // );

        // check to see if we got more then PULSES_LOWER_LIMIT pulses
        if (this->isr_store_.obstruction_low_count > PULSES_LOWER_LIMIT) {
            this->obstruction_state = ObstructionState::CLEAR;
            this->flags_.obstruction_sensor_detected = true;
        } else if (this->isr_store_.obstruction_low_count == 0) {
            // if there have been no pulses the line is steady high or low
            if (this->input_obst_pin_->digital_read() != this->flags_.obst_sleep_low) {
                // asleep
                last_asleep = current_millis;
            } else {
                // if the line is high and was last asleep more than 700ms ago, then
                // there is an obstruction present
                if (current_millis - last_asleep > 700) {
                    this->obstruction_state = ObstructionState::OBSTRUCTED;
                }
            }
        }
        last_millis = current_millis;
        this->isr_store_.obstruction_low_count = 0;
    }
}

void RATGDOComponent::query_status() { this->protocol_.call(QueryStatus { }); }

void RATGDOComponent::query_openings()
{
    this->protocol_.call(QueryOpenings { });
}

void RATGDOComponent::query_paired_devices()
{
    this->protocol_.call(QueryPairedDevicesAll { });
}

void RATGDOComponent::query_paired_devices(PairedDevice kind)
{
    this->protocol_.call(QueryPairedDevices { kind });
}

void RATGDOComponent::clear_paired_devices(PairedDevice kind)
{
    this->protocol_.call(ClearPairedDevices { kind });
}

void RATGDOComponent::sync()
{
    this->protocol_.sync();

    // dry contact protocol:
    // needed to trigger the initial state of the limit switch sensors
    // ideally this would be in drycontact::sync
#ifdef PROTOCOL_DRYCONTACT
#ifdef RATGDO_USE_ENCODER
    if (this->encoder_sensor_ != nullptr) {
        // Power-loss detection: if the saved position is outside calibrated bounds,
        // the door was moved while powered off. Clear calibration and re-learn.
        // enc_min_ and enc_max_ are the lowest and highest step counts whatever reverse_encoder
        // says; reverse only picks which of them is the closed end.
        if (flags_.enc_first_update) {
            flags_.enc_first_update = false;
            const bool contradiction = (flags_.enc_min_cal && enc_last_ < enc_min_)
                || (flags_.enc_max_cal && enc_last_ > enc_max_);
            if (contradiction) {
                ESP_LOGW(TAG, "Encoder moved while powered off; clearing calibration");
                reset_encoder_calibration();
            }
            // Publish the NVS-restored position
            encoder_sensor_->publish_state(static_cast<float>(enc_last_));
        }
        // A sync while the encoder sees the door moving (e.g. a sync button press) leaves the state
        // to the encoder: deriving one here would report STOPPED mid-move and cancel a position stop.
        if (this->enc_travel_dir_ != 0) {
            ESP_LOGD(TAG, "Door moving; encoder keeps the door state");
            return;
        }
        // Encoder mode: derive door state from saved calibration, no limit switches.
        if (this->flags_.enc_min_cal && this->flags_.enc_max_cal && this->enc_max_ != this->enc_min_) {
            this->encoder_apply_state(this->enc_last_);
        } else {
            ESP_LOGD(TAG, "Encoder not yet calibrated; door state unknown");
        }
        return; // skip limit-switch path
    }
#endif
    if (this->dry_contact_open_sensor_ != nullptr) {
        this->protocol_.set_open_limit(this->dry_contact_open_sensor_->state);
    }
    if (this->dry_contact_close_sensor_ != nullptr) {
        this->protocol_.set_close_limit(this->dry_contact_close_sensor_->state);
    }
#endif
}

void RATGDOComponent::set_door_state_expiry()
{
    uint32_t timeout_ms = DOOR_STATE_CALLBACK_TIMEOUT;
#if defined(PROTOCOL_DRYCONTACT) && defined(RATGDO_USE_ENCODER)
    // Without limit switches STOPPED, OPEN and CLOSED come from the encoder stopped watchdog
    timeout_ms += this->encoder_stopped_watchdog_ms();
#endif
    this->set_timeout(TIMEOUT_DOOR_STATE_EXPIRY, timeout_ms,
        [this]() {
            ESP_LOGW(TAG, "Door state callback expired, clearing");
            this->on_door_state_.clear();
        });
}

void RATGDOComponent::cancel_door_state_expiry()
{
    this->cancel_timeout(TIMEOUT_DOOR_STATE_EXPIRY);
}

void RATGDOComponent::cancel_pending_requests()
{
    // A new request supersedes work an earlier one left behind: a request waiting for STOPPED,
    // the position timer's stop, and a wrong-direction retry
    if (this->on_door_state_.count()) {
        this->on_door_state_.clear();
        this->cancel_door_state_expiry();
    }
    this->cancel_timeout(TIMEOUT_MOVE_TO_POSITION);
#if defined(RATGDO_USE_ENCODER) && ENC_DIRECTION_CORRECTION_ENABLED
    this->cancel_direction_correction();
#endif
}

#if defined(RATGDO_USE_ENCODER) && ENC_DIRECTION_CORRECTION_ENABLED
void RATGDOComponent::cancel_direction_correction()
{
    // The correction's STOP and its retry go together; one without the other would stop the
    // door and never retry, or retry a move nothing stopped
    this->cancel_timeout(TIMEOUT_DIRECTION_CORRECTION);
    this->enc_dir_correction_pending_ = false;
}
#endif

void RATGDOComponent::run_after_stop(float request)
{
    this->on_door_state([this, request](DoorState s) {
        if (s == DoorState::OPENING || s == DoorState::CLOSING) {
            // Motion reported while the stop lands (a coasting step); keep waiting
            this->run_after_stop(request);
        } else if (s != DoorState::STOPPED && s != DoorState::OPEN && s != DoorState::CLOSED) {
            ESP_LOGW(TAG, "Door did not stop, ignoring the queued request");
        } else if (request == AFTER_STOP_OPEN) {
            // A stop near an end is reported OPEN or CLOSED rather than STOPPED
            if (s != DoorState::OPEN) {
                this->door_open();
            }
        } else if (request == AFTER_STOP_CLOSE) {
            if (s != DoorState::CLOSED) {
                this->door_action(DoorAction::CLOSE);
            }
        } else {
            this->door_move_to_position(request); // returns early if already there
        }
    });
}

void RATGDOComponent::door_open()
{
#if defined(RATGDO_USE_ENCODER) && defined(PROTOCOL_DRYCONTACT)
    if (this->encoder_stop_outstanding()) {
        // A STOP was sent and the door still shows moving; another pulse now would start it again.
        // Open is now the latest request.
        this->run_after_stop(AFTER_STOP_OPEN);
        return;
    }
#endif
    if (*this->door_state == DoorState::OPENING) {
        if (this->on_door_state_.count()) {
            // A close or move is queued behind a STOP already sent; open is now the latest request
            this->run_after_stop(AFTER_STOP_OPEN);
        } else {
            // Already opening: a pending position stop or wrong-direction retry would stop or
            // reverse the door
            this->cancel_pending_requests();
#if defined(RATGDO_USE_ENCODER) && ENC_DIRECTION_CORRECTION_ENABLED
            this->enc_intended_dir_ = 1;
#endif
        }
        return; // gets ignored by opener
    }

    this->cancel_pending_requests();
#ifdef RATGDO_USE_ENCODER
    // Record intended direction so on_encoder_update can detect a wrong-way GDO response.
    enc_intended_dir_ = 1;
#endif
    this->door_action(DoorAction::OPEN);

    if (*this->opening_duration > 0) {
        // query state in case we don't get a status message
        this->set_timeout(
            TIMEOUT_DOOR_QUERY_STATE, (*this->opening_duration + 2) * 1000,
            [this]() {
                if (*this->door_state != DoorState::OPEN) {
                    this->query_status();
                }
            });
    }
}

void RATGDOComponent::door_close()
{
#if defined(RATGDO_USE_ENCODER) && defined(PROTOCOL_DRYCONTACT)
    if (this->encoder_stop_outstanding()) {
        // As in door_open(): another pulse now would start the stopping door again
        this->run_after_stop(AFTER_STOP_CLOSE);
        return;
    }
#endif
    if (*this->door_state == DoorState::CLOSING) {
        // Door is already heading in the right direction. If the user explicitly
        // requested CLOSE (e.g., after a partial move_to_position), remember the intent
        // so we retry once the door comes to rest (the move_to_position timer may
        // stop it before it reaches fully closed). This close also supersedes a position stop or
        // wrong-direction retry still pending.
        this->cancel_pending_requests();
#ifdef RATGDO_USE_ENCODER
        enc_intended_dir_ = -1;
        this->on_door_state([this](DoorState s) {
            if (s == DoorState::STOPPED) {
                this->door_close();
            }
        });
#endif
        return;
    }

    if (*this->door_state == DoorState::OPENING) {
        // have to stop door first, otherwise close command is ignored; a pending position stop
        // or direction retry must not send a second pulse while waiting for STOPPED
        this->cancel_pending_requests();
        this->door_action(DoorAction::STOP);
        this->run_after_stop(AFTER_STOP_CLOSE);
        return;
    }

    this->cancel_pending_requests();
#ifdef RATGDO_USE_ENCODER
    // Record intended direction so on_encoder_update can detect a wrong-way GDO response.
    // Set unconditionally here — mirrors door_open() — so the intent is captured regardless
    // of whether an obstruction sensor is present.
    enc_intended_dir_ = -1;
#endif
    if (this->flags_.obstruction_sensor_detected) {
        this->door_action(DoorAction::CLOSE);
    } else if (*this->door_state == DoorState::OPEN || *this->door_state == DoorState::STOPPED) {
        // ROW openers without obstruction sensors ignore explicit CLOSE commands.
        // As a compromise, when STOPPED we fallback to TOGGLE. The GDO will typically
        // reverse its last direction, so we cannot guarantee it will actually
        // close instead of opening, but it is better than silently failing.
        ESP_LOGD(TAG, "No obstruction sensors detected. Close using TOGGLE.");
        this->door_action(DoorAction::TOGGLE);
    }

    if (*this->closing_duration > 0) {
        float closing_delay_s = 0;
#ifdef RATGDO_USE_CLOSING_DELAY
        // door_action() holds the close back by closing_delay before the door starts moving
        closing_delay_s = *this->closing_delay;
#endif
        // query state in case we don't get a status message
        this->set_timeout(
            TIMEOUT_DOOR_QUERY_STATE, (closing_delay_s + *this->closing_duration + 2) * 1000,
            [this]() {
                if (*this->door_state != DoorState::CLOSED) {
                    this->query_status();
                }
            });
    }
}

void RATGDOComponent::door_stop()
{
    if (*this->door_state != DoorState::OPENING && *this->door_state != DoorState::CLOSING) {
#if defined(RATGDO_USE_ENCODER) && ENC_DIRECTION_CORRECTION_ENABLED
        // A wrong-way step can schedule a correction before motion is reported. Its STOP still
        // goes out (the door is moving), but stop means no retry afterwards.
        this->enc_dir_correction_pending_ = false;
#endif
        ESP_LOGW(TAG, "The door is not moving.");
        return;
    }
    this->cancel_pending_requests();
#if defined(RATGDO_USE_ENCODER) && ENC_DIRECTION_CORRECTION_ENABLED
    this->enc_intended_dir_ = 0;
#endif
    this->door_action(DoorAction::STOP);
}

void RATGDOComponent::door_toggle()
{
    // A toggle is the latest request; earlier queued or timed work would pulse the door again
    this->cancel_pending_requests();
    this->door_action(DoorAction::TOGGLE);
}

void RATGDOComponent::send_door_action(DoorAction action)
{
#if defined(RATGDO_USE_ENCODER) && defined(PROTOCOL_DRYCONTACT)
    // STOP is a toggle pulse here, and the door still shows moving until the encoder stopped
    // watchdog fires; a second STOP in that time would start the door again
    if (action == DoorAction::STOP) {
        if (this->encoder_stop_outstanding()) {
            ESP_LOGW(TAG, "Stop already sent, waiting for the door to report stopped");
            return;
        }
        this->enc_stop_sent_ms_ = millis() | 1; // 0 means none
        flags_.enc_reversal_after_stop = false; // a reversal already counting began before this STOP
    } else {
        this->enc_stop_sent_ms_ = 0;
    }
    // Every action is a pulse here. One ratgdo sends while the door moves (Home Assistant Stop,
    // Toggle or an Open while closing, a stop before a close or position move, a wrong-direction
    // correction) usually ends the move mid-travel, so it is handled like a position stop:
    // STOPPED, nothing learned. During a calibration move it would otherwise be saved as a
    // boundary. A pulse that reverses the door instead is unmarked by the reversal. Other than a
    // STOP, only a pulse once the door has stepped twice in a row the same way (or shows moving) is
    // marked, so a pulse during a one-step wobble at a limit is not.
    // An Open at OPEN or a Close at CLOSED sends no pulse (DryContact::door_action()), so it
    // marks nothing either.
    const bool no_pulse = (action == DoorAction::OPEN && *this->door_state == DoorState::OPEN)
        || (action == DoorAction::CLOSE && *this->door_state == DoorState::CLOSED);
    if (enc_travel_dir_ != 0 && !no_pulse
        && (action == DoorAction::STOP || flags_.enc_moving || *this->door_state == DoorState::OPENING || *this->door_state == DoorState::CLOSING)) {
        flags_.enc_commanded_stop_pending = true;
    }
#endif
    this->protocol_.door_action(action);
}

void RATGDOComponent::door_action(DoorAction action)
{
#ifdef RATGDO_USE_CLOSING_DELAY
    if (*this->closing_delay > 0 && (action == DoorAction::CLOSE || (action == DoorAction::TOGGLE && *this->door_state != DoorState::CLOSED))) {
        this->door_action_delayed = DoorActionDelayed::YES;
        this->set_timeout(TIMEOUT_DOOR_ACTION, *this->closing_delay * 1000, [this, action] {
            this->door_action_delayed = DoorActionDelayed::NO;
            this->send_door_action(action);
        });
    } else {
        this->send_door_action(action);
    }
#else
    this->send_door_action(action);
#endif
}

void RATGDOComponent::door_move_to_position(float position)
{
    if (*this->door_state == DoorState::OPENING || *this->door_state == DoorState::CLOSING) {
        this->cancel_pending_requests();
        this->door_action(DoorAction::STOP);
        this->run_after_stop(position);
        return;
    }

    auto delta = position - *this->door_position;
    if (delta == 0) {
        ESP_LOGD(TAG, "Door is already at position %.2f", position);
        return;
    }

    auto duration = delta > 0 ? *this->opening_duration : -*this->closing_duration;
    if (duration == 0) {
        ESP_LOGW(TAG, "I don't know duration, ignoring move to position");
        return;
    }

    this->cancel_pending_requests();
    auto operation_time = 1000 * duration * delta;
    this->door_move_delta = delta;
    ESP_LOGD(TAG, "Moving to position %.2f in %.1fs", position,
        operation_time / 1000.0);

#ifdef RATGDO_USE_ENCODER
    // Record intended direction so on_encoder_update can detect a wrong-way GDO response.
    // door_move_to_position calls door_action() directly (not door_open/door_close)
    // so we must set this here as well.
    enc_intended_dir_ = (delta > 0) ? 1 : -1;
#endif
    this->door_action(delta > 0 ? DoorAction::OPEN : DoorAction::CLOSE);
    this->set_timeout(TIMEOUT_MOVE_TO_POSITION, operation_time,
        [this] {
#if defined(RATGDO_USE_ENCODER) && !defined(PROTOCOL_DRYCONTACT)
            // Only a stop sent while the encoder sees the door moving marks the end of this move;
            // a flag left behind by a move that never stepped would misclassify a later one.
            // Dry contact marks every mid-move pulse in send_door_action().
            if (enc_travel_dir_ != 0) {
                flags_.enc_commanded_stop_pending = true;
            }
#endif
            this->door_action(DoorAction::STOP);
        });
}

void RATGDOComponent::cancel_position_sync_callbacks()
{
    if (this->door_start_moving != 0) {
        ESP_LOGD(TAG, "Cancelling position callbacks");
        this->cancel_timeout(TIMEOUT_MOVE_TO_POSITION);
        cancel_interval(INTERVAL_POSITION_SYNC);

        this->door_start_moving = 0;
        this->door_start_position = DOOR_POSITION_UNKNOWN;
        this->door_move_delta = DOOR_DELTA_UNKNOWN;
        // enc_intended_dir_ is intentionally NOT cleared here.
        // It persists until the direction is confirmed (first correct-direction encoder
        // tick clears it) or the door reaches the commanded boundary (received(OPEN/CLOSED)).
        // Clearing it here was wiping intent set by a close/open command that arrived
        // just before the door came to rest.
    }
}

void RATGDOComponent::light_on()
{
    this->light_state = LightState::ON;
    this->protocol_.light_action(LightAction::ON);
}

void RATGDOComponent::light_off()
{
    this->light_state = LightState::OFF;
    this->protocol_.light_action(LightAction::OFF);
}

void RATGDOComponent::light_toggle()
{
    this->light_state = light_state_toggle(*this->light_state);
    this->protocol_.light_action(LightAction::TOGGLE);
}

LightState RATGDOComponent::get_light_state() const
{
    return *this->light_state;
}

// Lock functions
void RATGDOComponent::lock()
{
    this->lock_state = LockState::LOCKED;
    this->protocol_.lock_action(LockAction::LOCK);
}

void RATGDOComponent::unlock()
{
    this->lock_state = LockState::UNLOCKED;
    this->protocol_.lock_action(LockAction::UNLOCK);
}

void RATGDOComponent::lock_toggle()
{
    this->lock_state = lock_state_toggle(*this->lock_state);
    this->protocol_.lock_action(LockAction::TOGGLE);
}

// Learn functions
void RATGDOComponent::activate_learn()
{
    this->protocol_.call(ActivateLearn { });
}

void RATGDOComponent::inactivate_learn()
{
    this->protocol_.call(InactivateLearn { });
}

// Subscribe implementations are now templates in ratgdo.h

// dry contact methods
void RATGDOComponent::set_dry_contact_open_sensor(
    esphome::binary_sensor::BinarySensor* dry_contact_open_sensor)
{
    dry_contact_open_sensor_ = dry_contact_open_sensor;
    dry_contact_open_sensor_->add_on_state_callback([this](bool sensor_value) {
        this->protocol_.set_open_limit(sensor_value);
        this->door_position = 1.0;
    });
}

void RATGDOComponent::set_dry_contact_close_sensor(
    esphome::binary_sensor::BinarySensor* dry_contact_close_sensor)
{
    dry_contact_close_sensor_ = dry_contact_close_sensor;
    dry_contact_close_sensor_->add_on_state_callback([this](bool sensor_value) {
        this->protocol_.set_close_limit(sensor_value);
        this->door_position = 0.0;
    });
}

#ifdef RATGDO_USE_ENCODER
void IRAM_ATTR HOT RATGDOStore::isr_encoder(RATGDOStore* arg)
{
    // Quadrature encoder lookup table
    // Index = (prev_state << 2) | curr_state, where state = (a << 1) | b
    // Maps every state transition to +1 (CW) or -1 (CCW)
    // Invalid transitions (skip-2 states from excessive bounce) map to 0
    static const int8_t ENC_TABLE[16] = {
        0,
        -1,
        +1,
        0, // prev=00 → {00,01,10,11}
        +1,
        0,
        0,
        -1, // prev=01 → {00,01,10,11}
        -1,
        0,
        0,
        +1, // prev=10 → {00,01,10,11}
        0,
        +1,
        -1,
        0, // prev=11 → {00,01,10,11}
    };
    bool a = arg->enc_pin_a.digital_read();
    bool b = arg->enc_pin_b.digital_read();
    uint8_t curr = (static_cast<uint8_t>(a) << 1) | static_cast<uint8_t>(b);
    int8_t step = ENC_TABLE[(arg->enc_prev_state << 2) | curr];
    arg->enc_prev_state = curr;

    if (step == 0)
        return; // invalid/skip-2 transition; update prev_state but don't count

    // Net running sum: accumulate signed steps and emit when the dominant
    // direction has built up 4 net counts. This tolerates an occasional
    // wrong-direction transition from noise.
    arg->enc_cycle_count += step;
    if (arg->enc_cycle_count >= 4) {
        arg->enc_delta += 1;
        arg->enc_cycle_count = 0;
    } else if (arg->enc_cycle_count <= -4) {
        arg->enc_delta -= 1;
        arg->enc_cycle_count = 0;
    }
}

void RATGDOComponent::set_encoder_sensor(esphome::sensor::Sensor* s)
{
    encoder_sensor_ = s;
    flags_.enc_first_update = 1; // flags_ zero-inits; set explicitly to match old { true } initialiser
    encoder_pref_ = global_preferences->make_preference<RATGDOEncoderSettings>(fnv1_hash("ratgdo_encoder"));
    RATGDOEncoderSettings saved;
    if (encoder_pref_.load(&saved)) {
        enc_min_ = saved.min;
        enc_max_ = saved.max;
        enc_last_ = saved.last;
        flags_.enc_min_cal = saved.min_calibrated;
        flags_.enc_max_cal = saved.max_calibrated;
        ESP_LOGD(TAG, "Encoder: loaded cal min=%d max=%d last=%d min_cal=%d max_cal=%d",
            enc_min_, enc_max_, enc_last_, flags_.enc_min_cal, flags_.enc_max_cal);
    } else {
        ESP_LOGD(TAG, "Encoder: no saved calibration");
    }
}

void RATGDOComponent::on_encoder_update(int16_t raw, uint32_t now_ms)
{
    int16_t delta = static_cast<int16_t>(raw - enc_last_);
    enc_last_ = raw;

    if (delta == 0)
        return;

    encoder_sensor_->publish_state(static_cast<float>(raw));

    // Track direction so check_encoder_stopped knows which boundary we hit.
    const int8_t prev_dir = enc_last_dir_;
    enc_last_dir_ = (delta > 0) ? 1 : -1;
    const uint32_t step_gap_ms = now_ms - enc_last_step_ms_;
    const bool resumed = enc_travel_dir_ == 0 && enc_last_step_ms_ != 0
        && step_gap_ms < ENC_STOPPED_WATCHDOG_MAX_MS && enc_last_dir_ == prev_dir;
    const bool continuing = enc_travel_dir_ != 0;
    enc_last_step_ms_ = now_ms;

    // Latch the travel direction from the first step of each move.
    // Subsequent steps opposite to the dominant direction are counted; only after
    // ENC_DIRECTION_CHANGE_THRESHOLD consecutive opposite steps is enc_travel_dir_
    // updated, filtering oscillations
    if (enc_travel_dir_ == 0) {
        enc_travel_dir_ = enc_last_dir_; // first step of a new move
        enc_reverse_count_ = 0;
        flags_.enc_commanded_stop_pending = false; // belongs to an earlier move
        flags_.enc_moving = false;
    } else if (enc_last_dir_ != enc_travel_dir_) {
#ifdef PROTOCOL_DRYCONTACT
        if (enc_reverse_count_ == 0) {
            flags_.enc_reversal_after_stop = this->enc_stop_sent_ms_ != 0;
        }
#endif
        if (++enc_reverse_count_ >= ENC_DIRECTION_CHANGE_THRESHOLD) {
            enc_travel_dir_ = enc_last_dir_; // confirmed real reversal
            enc_reverse_count_ = 0;
            flags_.enc_moving = true;
#ifdef PROTOCOL_DRYCONTACT
            // Every step of this reversal came after the STOP (the pulse reversed the door), so the
            // door is moving again and a new STOP must be sent. A reversal that began before the
            // STOP and is only confirmed by a coasting step keeps the STOP outstanding, and the
            // move still ends as a commanded stop.
            if (flags_.enc_reversal_after_stop || this->enc_stop_sent_ms_ == 0) {
                this->enc_stop_sent_ms_ = 0;
                flags_.enc_commanded_stop_pending = false; // the move a STOP ended is over
            }
#else
            flags_.enc_commanded_stop_pending = false; // the move a STOP ended is over
#endif
        }
    } else {
        // Two agreeing steps in a row are motion; a step back after a reverse one is a wobble
        if (enc_reverse_count_ == 0) {
            flags_.enc_moving = true;
        }
        enc_reverse_count_ = 0; // step agrees with dominant direction; reset counter
    }

    // Learn how slowly this door steps, so the stopped watchdog below does not fire between two
    // steps. Only gaps inside one move that continue the direction of travel count (not hover or
    // oscillation at a limit); a gap inside a move is under the 10 s watchdog cap, so it fits.
    if (continuing && enc_last_dir_ == prev_dir && enc_last_dir_ == enc_travel_dir_) {
        // Clamped: a loop stalled for over a minute must not wrap the gap to a small value
        enc_move_gap_ms_ = std::max(enc_move_gap_ms_,
            static_cast<uint16_t>(std::min<uint32_t>(step_gap_ms, ENC_STOPPED_WATCHDOG_MAX_MS)));
    }
    // A step that carries on in the same direction soon after a stop may mean the stop came too
    // early on a slow door. Its gap may also be a real pause, so it is not learned; instead the
    // watchdog waits the full cap until a gap inside this move has been measured.
    if (resumed) {
        flags_.enc_resumed = true;
    }

    ESP_LOGD(TAG, "Encoder: step=%d min=%d max=%d", raw, enc_min_, enc_max_);

    // Derive in_motion from enc_travel_dir_ (the confirmed dominant direction)
    // rather than enc_last_dir_ so that oscillation noise does not flip the
    // reported door state or cancel the move-to-position timer.
    // enc_travel_dir_ only changes after ENC_DIRECTION_CHANGE_THRESHOLD
    // consecutive opposite steps.
    int8_t effective_dir = (enc_travel_dir_ != 0) ? enc_travel_dir_ : enc_last_dir_;
    DoorState in_motion = (effective_dir > 0)
        ? (flags_.reverse_encoder ? DoorState::CLOSING : DoorState::OPENING)
        : (flags_.reverse_encoder ? DoorState::OPENING : DoorState::CLOSING);

    const bool calibrated = flags_.enc_min_cal && flags_.enc_max_cal && enc_max_ != enc_min_;
    if (calibrated) {
        int16_t dist_closed = static_cast<int16_t>(std::abs(raw - enc_min_));
        int16_t dist_open = static_cast<int16_t>(std::abs(raw - enc_max_));
        float pos;
        if (dist_closed <= 1 && dist_closed <= dist_open) {
            pos = flags_.reverse_encoder ? 1.0f : 0.0f;
        } else if (dist_open <= 1 && dist_open < dist_closed) {
            pos = flags_.reverse_encoder ? 0.0f : 1.0f;
        } else {
            pos = (float)(raw - enc_min_) / (float)(enc_max_ - enc_min_);
            if (flags_.reverse_encoder)
                pos = 1.0f - pos;
        }
        this->door_position = clamp(pos, 0.0f, 1.0f);

        // Check if the door moved in the opposite direction from what was commanded.
#if ENC_DIRECTION_CORRECTION_ENABLED
        // Only judge a direction the encoder has confirmed: right after a move ends, the old
        // direction stays latched until the stopped watchdog fires, and the first step of a new
        // move in the commanded direction would otherwise look wrong
        if (enc_intended_dir_ != 0 && enc_last_dir_ == enc_travel_dir_) {
            bool correct = (in_motion == DoorState::OPENING) == (enc_intended_dir_ > 0);
            if (!correct) {
                int8_t intended = enc_intended_dir_;
                enc_intended_dir_ = 0; // clear — correction is firing
                ESP_LOGD(TAG, "Wrong direction detected (wanted %s, got %s); stopping to correct",
                    intended > 0 ? "open" : "close",
                    in_motion == DoorState::OPENING ? "opening" : "closing");
                this->set_timeout(TIMEOUT_DIRECTION_CORRECTION, 500, [this] {
                    this->door_action(DoorAction::STOP);
                });
                // Cancel the door_open/door_close query-state safety timer so it
                // doesn't fire a spurious OPEN/CLOSED state after the correction cycle.
                this->cancel_timeout(TIMEOUT_DOOR_QUERY_STATE);
                // Defer the retry to check_encoder_stopped()
                enc_dir_correction_pending_ = true;
                enc_dir_correction_intended_ = intended;
            }
            // If correct direction: do NOT clear enc_intended_dir_ here.
            // It stays set so a mid-travel reversal (confirmed after
            // ENC_DIRECTION_CHANGE_THRESHOLD opposite ticks) can still trigger
            // the correction. check_encoder_stopped() clears it when the move ends.
        }
#endif // ENC_DIRECTION_CORRECTION_ENABLED
    }
#ifdef PROTOCOL_DRYCONTACT
    // No limit switches: the encoder is the only source of motion, so report it during the
    // calibration moves too, or the door shows its last end state and a Stop is refused.
    constexpr bool report_motion = true;
#else
    // Security+ reports motion from the protocol; the encoder adds it once both ends are known.
    const bool report_motion = calibrated;
#endif
    if (report_motion)
        this->encoder_received(in_motion);

    set_timeout(scheduler_ids::TIMEOUT_ENCODER_STOPPED, this->encoder_stopped_watchdog_ms(),
        [this] { this->check_encoder_stopped(); });
#ifdef PROTOCOL_DRYCONTACT
    // The stop report moved later, so a callback waiting for a STOP we sent (close or move after a
    // stop) must not expire first; other callbacks keep their normal expiry
    if (this->on_door_state_.count() && this->encoder_stop_outstanding()) {
        this->set_door_state_expiry();
    }
#endif
}

#ifdef PROTOCOL_DRYCONTACT
bool RATGDOComponent::encoder_stop_outstanding() const
{
    // A STOP was sent and the door has not reported a new state yet. Bounded by the time a stopped
    // door takes to be reported (the stopped watchdog plus coasting), so a door restarted from the
    // wall in the meantime can be stopped again.
    // A door still shown stopped (a timed move stopped before motion was reported) has no stop
    // report coming, so nothing is outstanding then.
    // The stamp has its low bit forced on, so drop it before measuring the time since
    return this->enc_stop_sent_ms_ != 0
        && (*this->door_state == DoorState::OPENING || *this->door_state == DoorState::CLOSING)
        && millis() - (this->enc_stop_sent_ms_ & ~1u) < this->encoder_stopped_watchdog_ms() + DOOR_STATE_CALLBACK_TIMEOUT;
}
#endif

uint32_t RATGDOComponent::encoder_stopped_watchdog_ms() const
{
    // Twice the largest step gap seen, from the last completed move or this one. Until a gap has
    // been measured (first move after boot, or a move resumed right after a stop) wait the full
    // cap, so a slow door is not cut off before its next step.
    if (flags_.enc_resumed && enc_move_gap_ms_ == 0) {
        return ENC_STOPPED_WATCHDOG_MAX_MS;
    }
    const uint32_t gap_ms = std::max(enc_step_gap_ms_, enc_move_gap_ms_);
    return gap_ms == 0 ? ENC_STOPPED_WATCHDOG_MAX_MS
                       : clamp(2 * gap_ms, ENC_STOPPED_WATCHDOG_MIN_MS, ENC_STOPPED_WATCHDOG_MAX_MS);
}

void RATGDOComponent::check_encoder_stopped()
{
    ESP_LOGI(TAG, "Encoder stopped: step=%d min=%d max=%d dir=%d", enc_last_, enc_min_, enc_max_, enc_travel_dir_);
    bool update_pref = false;

    // Use the latched travel direction rather than enc_last_dir_ so that
    // magnet-hover oscillations at a limit do not corrupt boundary classification.
    const bool decreasing = (enc_travel_dir_ < 0);

    // Clear enc_travel_dir_ now so the next move starts with a fresh latch.
    enc_travel_dir_ = 0;
    enc_reverse_count_ = 0;
    flags_.enc_resumed = false;
#ifdef PROTOCOL_DRYCONTACT
    // The door stopped, which answers any STOP sent, even if the state it resolves to is unchanged
    this->enc_stop_sent_ms_ = 0;
#endif
    // The largest step gap of this move sizes the watchdog of the next one; a move with no
    // measured gap (a single step) keeps the previous value
    if (enc_move_gap_ms_ != 0) {
        enc_step_gap_ms_ = enc_move_gap_ms_;
        enc_move_gap_ms_ = 0;
    }
    // Clear enc_intended_dir_ so a stale intent from a previous ratgdo command
    // cannot trigger the wrong-direction correction on a subsequent wall-control command
    enc_intended_dir_ = 0;
#ifdef PROTOCOL_DRYCONTACT
    // The door has stopped. A position timer still pending would send its STOP pulse to a
    // stationary door, which starts a single-button opener; this matters when the reported state
    // does not change (a move that ends where it started), since only a change cancels the timer.
    this->cancel_timeout(TIMEOUT_MOVE_TO_POSITION);
#endif
    const DoorState boundary_state = decreasing
        ? (flags_.reverse_encoder ? DoorState::OPEN : DoorState::CLOSED)
        : (flags_.reverse_encoder ? DoorState::CLOSED : DoorState::OPEN);

    // A stop ratgdo sent mid-move (TIMEOUT_MOVE_TO_POSITION, or on dry contact any pulse, see
    // send_door_action()) is never a limit: the door may have landed near a boundary by coincidence,
    // or a boundary may still be uncalibrated after a calibration reset. Report STOPPED, or the
    // calibrated end if the door ran on to it; such a stop never learns or snaps a boundary, it only
    // widens a calibrated one the door stopped past.
    if (flags_.enc_commanded_stop_pending) {
        flags_.enc_commanded_stop_pending = false;
        // Keep the count, so a reboot resumes from here
        this->widen_encoder_limits();
        update_pref = true;
        if (!flags_.enc_min_cal || !flags_.enc_max_cal) {
            // No calibrated range to place the door in (a stop during a calibration move): use the
            // same best guess a stop without a known position gets, not the end it left
            this->door_position = 0.5;
            this->encoder_received(DoorState::STOPPED);
        } else if (decreasing ? enc_last_ <= enc_min_ : enc_last_ >= enc_max_) {
            // The door ran on to (or past) the calibrated end it was heading for: the pulse did not
            // stop it, so report that end. A later request queued behind the stop then sees where
            // the door really is (a Close queued behind it must not pulse a closed door).
            this->encoder_received(boundary_state);
        } else {
            this->encoder_received(DoorState::STOPPED);
        }
    } else if (decreasing ? (flags_.enc_max_cal && !flags_.enc_min_cal && std::abs(enc_last_ - enc_max_) <= 1)
                          : (flags_.enc_min_cal && !flags_.enc_max_cal && std::abs(enc_last_ - enc_min_) <= 1)) {
        // Calibrating, back within a step of the one calibrated end after a wobble away from it:
        // the door is still at that end, which is not the end it was heading for
        this->widen_encoder_limits();
        update_pref = true;
        this->encoder_received(boundary_state == DoorState::CLOSED ? DoorState::OPEN : DoorState::CLOSED);
    } else if (!flags_.enc_min_cal || !flags_.enc_max_cal) {
        // Calibrating: set this end, the first time it is seen or again when the same direction
        // is hit twice before the other end was seen.
        const bool initial = decreasing ? !flags_.enc_min_cal : !flags_.enc_max_cal;
        if (decreasing) {
            enc_min_ = enc_last_;
            flags_.enc_min_cal = true;
        } else {
            enc_max_ = enc_last_;
            flags_.enc_max_cal = true;
        }
        update_pref = true;
        this->encoder_received(boundary_state);
        if (initial) {
            ESP_LOGD(TAG, "Encoder: initial %s boundary set to %d", decreasing ? "lower(min)" : "upper(max)", enc_last_);
        } else {
            ESP_LOGD(TAG, "Encoder: re-set %s boundary to %d", decreasing ? "lower(min)" : "upper(max)", enc_last_);
        }
    } else {
        // Check if we stopped within 1 pulse of a limit.
        int16_t target_closed = flags_.reverse_encoder ? enc_max_ : enc_min_;
        int16_t target_open = flags_.reverse_encoder ? enc_min_ : enc_max_;
        int16_t dist_closed = static_cast<int16_t>(std::abs(enc_last_ - target_closed));
        int16_t dist_open = static_cast<int16_t>(std::abs(enc_last_ - target_open));

        // Define approaching flags dynamically
        const bool approaching_closed = (decreasing == !flags_.reverse_encoder);
        const bool approaching_open = (decreasing == flags_.reverse_encoder);

        // A door moving 'beyond' a limit is just moving towards it and overshooting.
        // So beyond_open means it is approaching OPEN and overshot.
        const bool beyond_open = approaching_open && (decreasing ? (enc_last_ < enc_min_) : (enc_last_ > enc_max_));
        const bool beyond_closed = approaching_closed && (decreasing ? (enc_last_ < enc_min_) : (enc_last_ > enc_max_));

        if (dist_closed <= 1 && dist_closed <= dist_open && approaching_closed) {
            // Snap CLOSED boundary — only when approaching CLOSED.
            if (decreasing)
                enc_min_ = enc_last_;
            else
                enc_max_ = enc_last_;
            update_pref = true;
            ESP_LOGI(TAG, "Encoder: CLOSED boundary snapped to %d (min=%d max=%d)", enc_last_, enc_min_, enc_max_);
            this->encoder_received(DoorState::CLOSED);
        } else if (dist_open <= 1 && dist_open < dist_closed && approaching_open) {
            // Snap OPEN boundary — only when approaching OPEN.
            if (decreasing)
                enc_min_ = enc_last_;
            else
                enc_max_ = enc_last_;
            update_pref = true;
            ESP_LOGI(TAG, "Encoder: OPEN boundary snapped to %d (min=%d max=%d)", enc_last_, enc_min_, enc_max_);
            this->encoder_received(DoorState::OPEN);
        } else if (beyond_open) {
            // Door stopped past the known OPEN boundary — extend it and snap OPEN.
            if (decreasing)
                enc_min_ = enc_last_;
            else
                enc_max_ = enc_last_;
            update_pref = true;
            ESP_LOGI(TAG, "Encoder: OPEN boundary extended to %d (min=%d max=%d)", enc_last_, enc_min_, enc_max_);
            this->encoder_received(DoorState::OPEN);
        } else if (beyond_closed) {
            // Door stopped past the known CLOSED boundary — extend it and snap CLOSED.
            if (decreasing)
                enc_min_ = enc_last_;
            else
                enc_max_ = enc_last_;
            update_pref = true;
            ESP_LOGI(TAG, "Encoder: CLOSED boundary extended to %d (min=%d max=%d)", enc_last_, enc_min_, enc_max_);
            this->encoder_received(DoorState::CLOSED);
        } else {
            // Within a step of a boundary after a wobble away from it (the move was latched in the
            // away direction), the door is still at that end, as sync() would report it. The
            // boundary only moves if the wobble ended past it. Save the position so a reboot
            // restores this end.
            const DoorState end_state = encoder_end_state(dist_closed, dist_open);
            if (end_state != DoorState::STOPPED) {
                this->widen_encoder_limits();
                update_pref = true;
            }
            this->encoder_received(end_state);
        }
    }

    if (update_pref) {
        RATGDOEncoderSettings s;
        s.min = enc_min_;
        s.max = enc_max_;
        s.last = enc_last_;
        s.min_calibrated = flags_.enc_min_cal;
        s.max_calibrated = flags_.enc_max_cal;
        encoder_pref_.save(&s);
    }

#if ENC_DIRECTION_CORRECTION_ENABLED
    // If a wrong-direction correction was pending, retry the intended action now that
    // the encoder has confirmed the door has actually stopped.
    if (enc_dir_correction_pending_) {
        enc_dir_correction_pending_ = false;
        int8_t intended = enc_dir_correction_intended_;
        enc_dir_correction_intended_ = 0;
        auto action = (intended > 0) ? DoorAction::OPEN : DoorAction::CLOSE;
        ESP_LOGD(TAG, "Direction correction retry: door stopped, sending %s",
            intended > 0 ? "OPEN" : "CLOSE");
        this->door_action(action);
    }
#endif
}

void RATGDOComponent::reset_encoder_calibration()
{
    enc_min_ = enc_max_ = enc_last_ = 0;
    flags_.enc_min_cal = flags_.enc_max_cal = false;
    enc_travel_dir_ = 0;
    enc_reverse_count_ = 0;
    RATGDOEncoderSettings s;
    s.min = 0;
    s.max = 0;
    s.last = 0;
    s.min_calibrated = false;
    s.max_calibrated = false;
    encoder_pref_.save(&s);
    if (encoder_sensor_ != nullptr)
        encoder_sensor_->publish_state(0.0f);
    ESP_LOGI(TAG, "Encoder calibration and step counter cleared; will re-learn on next full open/close cycle");
}

void RATGDOComponent::encoder_apply_state(int16_t raw)
{
    int16_t target_closed = flags_.reverse_encoder ? enc_max_ : enc_min_;
    int16_t target_open = flags_.reverse_encoder ? enc_min_ : enc_max_;
    int16_t dist_closed = static_cast<int16_t>(std::abs(raw - target_closed));
    int16_t dist_open = static_cast<int16_t>(std::abs(raw - target_open));

    if (enc_max_ != enc_min_) {
        float pos = (float)(raw - enc_min_) / (float)(enc_max_ - enc_min_);
        if (flags_.reverse_encoder)
            pos = 1.0f - pos;
        this->door_position = clamp(pos, 0.0f, 1.0f);
    }

    ESP_LOGI(TAG, "Encoder: step=%d min=%d max=%d dist_closed=%d dist_open=%d reversed=%d",
        raw, enc_min_, enc_max_, dist_closed, dist_open, flags_.reverse_encoder);

    this->received(encoder_end_state(dist_closed, dist_open));
}

void RATGDOComponent::recalculate_encoder_state()
{
    if (flags_.enc_min_cal && flags_.enc_max_cal && enc_max_ != enc_min_)
        encoder_apply_state(enc_last_);
}
#endif

} // namespace esphome::ratgdo
