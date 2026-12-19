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
// How long a command queued behind a STOP waits for the door to report it stopped
// (Security+ 1.0 has its own). Status updates arrive every
// ~200-400 ms during movement, so 2 seconds gives ample margin.
static constexpr uint32_t DOOR_STATE_CALLBACK_TIMEOUT = 2000;
// A position move shorter than this is skipped: its STOP would go out before the opener has taken
// the move (a Security+ 2.0 press is released after 150 ms, a dry contact pulse lasts 500 ms)
static constexpr float MIN_POSITION_MOVE_MS = 1000;

using namespace scheduler_ids;
} // namespace esphome::ratgdo

#define RATGDO_DOOR_CONTROL_IMPL
#include "door_control_impl.h"

namespace esphome::ratgdo {

template class DoorControl<RATGDOComponent>;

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

void RATGDOComponent::setup()
{
#if !defined(USE_ESP8266) || defined(PROTOCOL_DRYCONTACT)
    // On ESP8266 the uart: block already set these pins up for Security+
    // ESP32 Security+ 1.0: RatgdoUART::begin() drives TX low itself
#if !defined(USE_ESP32) || !defined(PROTOCOL_SECPLUSV1)
    this->output_gdo_pin_->setup();
    this->output_gdo_pin_->pin_mode(gpio::FLAG_OUTPUT);
#endif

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
                on_encoder_update(enc_last_ + delta);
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

// The opener broadcasts TTC_COUNTDOWN about once a minute while counting (63s
// apart in testing), so a 90s watchdog only fires when the broadcasts stop.
// Then the TTC state is no longer trusted: back to unknown, and sync again.
void RATGDOComponent::restart_ttc_watchdog()
{
    this->set_timeout(scheduler_ids::TTC_COUNTDOWN_WATCHDOG, TTC_COUNTDOWN_WATCHDOG_TIMEOUT * 1000, [this]() {
        this->stop_ttc_watchdog_and_decrementer();
        this->set_ttc_state_and_countdown(TtcState::TTC_UNKNOWN, TTC_COUNTDOWN_UNKNOWN);
        this->ttc_limit = TTC_LIMIT_UNKNOWN;
        this->sync();
    });
}

// Counts the countdown down locally between the opener's broadcasts, which resync it
void RATGDOComponent::start_ttc_decrementer()
{
    this->set_interval(scheduler_ids::TTC_COUNTDOWN_LOCAL_DECREMENT, TTC_COUNTDOWN_LOCAL_DECREMENT_INTERVAL * 1000, [this]() {
        uint16_t current = *this->ttc_countdown;
        if (current == TTC_COUNTDOWN_UNKNOWN) {
            return;
        }
        if (current > TTC_COUNTDOWN_LOCAL_DECREMENT_INTERVAL) {
            this->ttc_countdown = current - TTC_COUNTDOWN_LOCAL_DECREMENT_INTERVAL;
        } else {
            // Ran out: the opener sends CLOSING_ALERT and flashes and beeps for about 8s before closing
            this->cancel_interval(scheduler_ids::TTC_COUNTDOWN_LOCAL_DECREMENT);
            this->ttc_countdown = 0;
        }
    });
}

void RATGDOComponent::stop_ttc_watchdog_and_decrementer()
{
    this->cancel_timeout(scheduler_ids::TTC_COUNTDOWN_WATCHDOG);
    this->cancel_interval(scheduler_ids::TTC_COUNTDOWN_LOCAL_DECREMENT);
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

void RATGDOComponent::received(const TtcLimit limit)
{
    ESP_LOGD(TAG, "TTC limit: %ds", limit.seconds);
    this->ttc_limit = limit.seconds;
}

void RATGDOComponent::received(const TtcCountdown countdown)
{
    ESP_LOGD(TAG, "TTC countdown: %ds", countdown.seconds);
    if (ttc_is_holding(*this->ttc_state)) {
        // The opener only broadcasts a countdown while counting, so the hold ttc_toggle_hold() assumed did not take
        ESP_LOGW(TAG, "TTC countdown while holding; the opener is still counting");
        this->set_ttc_state_and_countdown(TtcState::TTC_ENABLED_COUNTING, countdown.seconds);
        this->start_ttc_decrementer();
    } else {
        this->ttc_countdown = countdown.seconds;
    }
    if (ttc_is_counting(*this->ttc_state)) {
        this->restart_ttc_watchdog();
    }
}

// The opener's TTC state is what the TTC entities follow
void RATGDOComponent::received(const TtcState state)
{
    ESP_LOGD(TAG, "TTC state=%s", LOG_STR_ARG(TtcState_to_string(state)));
    bool was_counting = ttc_is_counting(*this->ttc_state);
    bool counting = ttc_is_counting(state);
    // Only COUNTING has a countdown; it may have arrived before this state
    this->set_ttc_state_and_countdown(state, counting ? *this->ttc_countdown : 0);
    if (counting) {
        if (!was_counting) {
            // Once per countdown: restarting the interval on every broadcast would make the ticks jitter
            this->start_ttc_decrementer();
        }
        this->restart_ttc_watchdog();
    } else if (!ttc_is_initializing(state)) {
        this->stop_ttc_watchdog_and_decrementer();
    }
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
        // Encoder mode: derive door state from saved calibration, no limit switches.
        if (this->flags_.enc_min_cal && this->flags_.enc_max_cal && this->enc_max_ != this->enc_min_) {
            int16_t range = static_cast<int16_t>(std::abs(this->enc_max_ - this->enc_min_));
            int16_t target_closed = this->flags_.reverse_encoder ? this->enc_max_ : this->enc_min_;
            int16_t target_open = this->flags_.reverse_encoder ? this->enc_min_ : this->enc_max_;
            int16_t dist_closed = static_cast<int16_t>(std::abs(this->enc_last_ - target_closed));
            int16_t dist_open = static_cast<int16_t>(std::abs(this->enc_last_ - target_open));
            (void)range;
            float pos = (float)(this->enc_last_ - this->enc_min_) / (float)(this->enc_max_ - this->enc_min_);
            if (this->flags_.reverse_encoder)
                pos = 1.0f - pos;
            this->door_position = clamp(pos, 0.0f, 1.0f);
            if (dist_closed <= 1 && dist_closed <= dist_open) {
                this->received(DoorState::CLOSED);
            } else if (dist_open <= 1 && dist_open < dist_closed) {
                this->received(DoorState::OPEN);
            } else {
                this->received(DoorState::STOPPED);
            }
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

void RATGDOComponent::ttc_toggle_hold()
{
    if (!ttc_is_enabled(*this->ttc_state)) {
        return;
    }

    ESP_LOGD(TAG, "Toggle TTC");
    this->protocol_.call(TtcActionTx { });

    // The opener can take up to 25s to report a hold, so apply it now. A release
    // waits for the opener, which decides between COUNTING and READY.
    if (!ttc_is_holding(*this->ttc_state)) {
        this->stop_ttc_watchdog_and_decrementer();
        this->set_ttc_state_and_countdown(TtcState::TTC_ENABLED_HOLDING, 0);
    }
}

// The countdown sensor shows unknown unless counting, so a state change
// republishes it even when the countdown value stays the same
void RATGDOComponent::set_ttc_state_and_countdown(TtcState state, uint16_t countdown)
{
    bool state_changed = (state != *this->ttc_state);
    bool countdown_changed = (countdown != *this->ttc_countdown);
    this->ttc_state = state;
    this->ttc_countdown = countdown;
    if (state_changed && !countdown_changed) {
        this->ttc_countdown.notify();
    }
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

#endif

} // namespace esphome::ratgdo
