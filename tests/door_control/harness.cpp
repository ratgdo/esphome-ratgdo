// Builds DoorControl and DoorEncoder (components/ratgdo/door_control*.h, door_encoder*.h) against a
// fake host so pytest can drive them through ctypes. The fake host mirrors the members of
// RATGDOComponent they use.
// The protocol is the real Secplus1Door (secplus1_door*.h) on Security+ 1.0 builds, where every byte
// it would send to the opener is an event, and the real DryContactDoor (dry_contact_door*.h) on dry
// contact builds, where every pin it drives is an event, and the real Secplus2Door with Secplus2Ttc
// (secplus2_door*.h, secplus2_ttc*.h) on Security+ 2.0 builds, where every packet it sends is an event.
// The packet readers (secplus1_receive*.h, secplus2_receive*.h) read a fake UART the test feeds bytes.
// Time only moves when the test calls dc_advance().

// Codegen sets these from the entities a board has; the harness shows both unless a variant says
#ifndef RATGDO_TTC_LIMIT_OBSERVED
#define RATGDO_TTC_LIMIT_OBSERVED 1
#endif
#ifndef RATGDO_BATTERY_STATE_OBSERVED
#define RATGDO_BATTERY_STATE_OBSERVED 1
#endif
#ifndef RATGDO_TTC_COUNTDOWN_OBSERVED
#define RATGDO_TTC_COUNTDOWN_OBSERVED 1
#endif

#include <algorithm>
#include <array>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <deque>
#include <functional>
#include <optional>
#include <string>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

#include "esphome/core/gpio.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "esphome/core/preferences.h"

#include "door_control.h"
#include "door_protocol.h"
#include "encoder_input.h"
#include "encoder_tracker.h"
#include "observable.h"
#include "ratgdo_state.h"
#include "text_sensor/ttc_close_at.h"
#ifdef PROTOCOL_SECPLUSV1
#include "secplus1_door.h"
#ifdef ECHO_HANDLING // the reader as an ESP8266 has it; the rest of the build is not an ESP8266's
#define USE_ESP8266
#endif
#include "secplus1_receive.h"
#undef USE_ESP8266
#include "secplus1_transmit.h"
#include <queue>
#endif
#ifdef PROTOCOL_DRYCONTACT
#include "dry_contact_door.h"
#endif
#ifdef PROTOCOL_SECPLUSV2
#include "secplus2_door.h"
#include "secplus2_receive.h"
#include "secplus2_ttc.h"
#endif

namespace esphome {

static uint32_t g_now = 0;
static std::string g_events;

uint32_t millis() { return g_now; }

// Appends "<ms> <prefix><message>" to the event list, however long the message is
static void vevent(const char* prefix, const char* format, va_list args)
{
    va_list copy;
    va_copy(copy, args);
    const int len = vsnprintf(nullptr, 0, format, copy);
    va_end(copy);
    std::string message(len > 0 ? len : 0, '\0');
    vsnprintf(message.data(), message.size() + 1, format, args);
    g_events += std::to_string(g_now) + " " + prefix + message + "\n";
}

static void event(const char* format, ...) __attribute__((format(printf, 1, 2)));
static void event(const char* format, ...)
{
    va_list args;
    va_start(args, format);
    vevent("", format, args);
    va_end(args);
}

void test_log(char level, const char* tag, const char* format, ...)
{
    (void)tag;
    const char prefix[] = { 'l', 'o', 'g', ' ', level, ' ', '\0' };
    va_list args;
    va_start(args, format);
    vevent(prefix, format, args);
    va_end(args);
}

namespace sensor {
    class Sensor {
    public:
        float shown { -1 };
        void publish_state(float value) { this->shown = value; }
    };
} // namespace sensor

namespace ratgdo {

    void log_observer_overflow() { event("log E observer overflow"); }
    void log_multiple_subscribers() { event("log E multiple subscribers"); }

    ESPHOME_LOG_TAG(TAG, "ratgdo");

    namespace scheduler_ids {
        enum : uint32_t {
            TIMEOUT_DOOR_QUERY_STATE = 100,
            TIMEOUT_DOOR_ACTION,
            TIMEOUT_MOVE_TO_POSITION,
            TIMEOUT_DOOR_STATE_EXPIRY,
            TIMEOUT_DOOR_MOVING_EXPIRY,
            TIMEOUT_ENCODER_STOPPED,
            TIMEOUT_DOOR_PENDING_EXPIRY,
            TIMEOUT_DIR_CORRECTION,
            TIMEOUT_COMMAND_RERUN,
            INTERVAL_POSITION_SYNC,
            TIMEOUT_WALL_PANEL_EMULATION,
            TIMEOUT_DOOR_CONFIRM_STATE,
            TIMEOUT_TTC_QUERY,
            TIMEOUT_TTC_ANSWER,
            TIMEOUT_TTC_COUNTING_CHECK,
            TIMEOUT_BATTERY_SETTLED,
            TIMEOUT_BATTERY_QUERY,
            TIMEOUT_BEAM_BROKEN,
            TIMEOUT_DOOR_LEAVING,
            TIMEOUT_DRY_CONTACT_PRESS,
            TIMER_ID_END, // keep last: timer_pending() looks names up below it
        };
    } // namespace scheduler_ids
    using namespace scheduler_ids;

    static const char* timer_name(uint32_t id)
    {
        switch (id) {
        case TIMEOUT_DOOR_QUERY_STATE:
            return "query_state";
        case TIMEOUT_DOOR_ACTION:
            return "door_action";
        case TIMEOUT_MOVE_TO_POSITION:
            return "move_to_position";
        case TIMEOUT_DOOR_STATE_EXPIRY:
            return "door_state_expiry";
        case TIMEOUT_DOOR_MOVING_EXPIRY:
            return "door_moving_expiry";
        case TIMEOUT_DOOR_CONFIRM_STATE:
            return "confirm_state";
        case TIMEOUT_ENCODER_STOPPED:
            return "encoder_stopped";
        case TIMEOUT_DOOR_PENDING_EXPIRY:
            return "door_control_expiry";
        case TIMEOUT_DIR_CORRECTION:
            return "dir_correction";
        case TIMEOUT_COMMAND_RERUN:
            return "command_rerun";
        case INTERVAL_POSITION_SYNC:
            return "position_sync";
        case TIMEOUT_WALL_PANEL_EMULATION:
            return "wall_panel_emulation";
        case TIMEOUT_TTC_QUERY:
            return "ttc_query";
        case TIMEOUT_TTC_ANSWER:
            return "ttc_answer";
        case TIMEOUT_TTC_COUNTING_CHECK:
            return "ttc_counting_check";
        case TIMEOUT_BATTERY_SETTLED:
            return "battery_settled";
        case TIMEOUT_BATTERY_QUERY:
            return "battery_query";
        case TIMEOUT_BEAM_BROKEN:
            return "beam_broken";
        case TIMEOUT_DOOR_LEAVING:
            return "door_leaving";
        case TIMEOUT_DRY_CONTACT_PRESS:
            return "dry_contact_press";
        default:
            return "anonymous";
        }
    }

    class FakeHost;

#ifndef PROTOCOL_DRYCONTACT
    // What the packet reader uses of RatgdoUART: the bytes received and not read yet
    struct FakeUart {
        std::deque<uint8_t> rx;
        int available() const { return static_cast<int>(this->rx.size()); }
        uint8_t read()
        {
            const uint8_t byte = this->rx.front();
            this->rx.pop_front();
            return byte;
        }
    };
    // A packet the reader completed is an event
    template <size_t N>
    void packet_event(const uint8_t (&packet)[N])
    {
        char hex[format_hex_pretty_size(N)];
        event("packet %s", format_hex_pretty_to(hex, packet, N));
    }
#endif

#ifdef PROTOCOL_SECPLUSV1
    // Secplus1 with the members its door sequencing, command handling, wall panel emulation and
    // transmit queue use, and its packet reader; bytes sent are recorded
    struct FakeProtocol : public secplus1::Secplus1Door<FakeProtocol>, public secplus1::Secplus1Receive<FakeProtocol>, public secplus1::Secplus1Transmit<FakeProtocol> {
        friend class secplus1::Secplus1Door<FakeProtocol>;
        friend class secplus1::Secplus1Receive<FakeProtocol>;
        friend class secplus1::Secplus1Transmit<FakeProtocol>;
        using secplus1::Secplus1Receive<FakeProtocol>::read_command;
        using secplus1::Secplus1Transmit<FakeProtocol>::toggle_lock;
        using secplus1::Secplus1Transmit<FakeProtocol>::transmit_if_due;
        using secplus1::Secplus1Door<FakeProtocol>::door_status_received;
        using secplus1::Secplus1Door<FakeProtocol>::handle_command;

        FakeHost* host { nullptr };
        FakeHost* ratgdo_ { nullptr };
        DoorState door_state { DoorState::UNKNOWN };
        DoorState maybe_door_state { DoorState::UNKNOWN };
        LightState light_state { LightState::UNKNOWN };
        LightState maybe_light_state { LightState::UNKNOWN };
        LockState lock_state { LockState::UNKNOWN };
        LockState maybe_lock_state { LockState::UNKNOWN };
        secplus1::WallPanelEmulationState wall_panel_emulation_state_ { secplus1::EMULATION_AT_BOOT };
        uint32_t wall_panel_emulation_start_ { 0 };
        uint32_t last_status_query_ { 0 };
        struct {
            uint8_t door_moving : 1;
            uint8_t is_0x37_panel : 1;
            uint8_t rx_reading_msg : 1;
            uint8_t held : 3;
        } flags_ { };
        FakeUart uart_;
        secplus1::RxPacket rx_packet_ { };
#ifdef ECHO_HANDLING
        uint8_t echo_byte_ { 0 };
        uint8_t echo_after_ { 0 };
#endif
        void print_rx_packet(const secplus1::RxPacket&) const { }
        optional<secplus1::RxCommand> decode_packet(const secplus1::RxPacket& packet) const
        {
            packet_event(packet);
            return secplus1::RxCommand { secplus1::to_CommandType(packet[0], secplus1::CommandType::UNKNOWN), packet[1] };
        }

        uint32_t last_rx_ { 0 };
        uint32_t last_tx_ { 0 };
        std::priority_queue<secplus1::TxCommand, std::vector<secplus1::TxCommand>, secplus1::FirstToSend> pending_tx_;

        // A byte written to the bus
        void transmit_byte(uint32_t value)
        {
            event("sent %02X", value);
            this->last_tx_ = millis();
        }

        // Each byte queued is an event, then it goes to the real queue
        void enqueue_transmit(secplus1::CommandType cmd)
        {
            event("tx %s", secplus1::CommandType_to_string(cmd));
            secplus1::Secplus1Transmit<FakeProtocol>::enqueue_transmit(cmd);
        }
        void enqueue_transmit(secplus1::CommandType cmd, uint32_t time)
        {
            if (time == g_now) {
                event("tx %s", secplus1::CommandType_to_string(cmd));
            } else {
                event("tx %s in %u", secplus1::CommandType_to_string(cmd), time - g_now);
            }
            secplus1::Secplus1Transmit<FakeProtocol>::enqueue_transmit(cmd, time);
        }
    };
#elif defined(PROTOCOL_DRYCONTACT)
    // An output pin; every write is an event
    struct FakePin {
        const char* name;
        void digital_write(bool value) { event("pin %s %d", this->name, value); }
    };

    // DryContact with the members its door handling uses
    struct FakeProtocol : public dry_contact::DryContactDoor<FakeProtocol> {
        friend class dry_contact::DryContactDoor<FakeProtocol>;
        using dry_contact::DryContactDoor<FakeProtocol>::PULSE_AVERAGE_CHECKS;
        using dry_contact::DryContactDoor<FakeProtocol>::HOLD_MS;
        using dry_contact::DryContactDoor<FakeProtocol>::REVERSAL_BREAK_MS;
        using dry_contact::DryContactDoor<FakeProtocol>::BREAK_COUNTED;
        using dry_contact::DryContactDoor<FakeProtocol>::blocked_ms_;
#ifndef RATGDO_USE_ENCODER
        using dry_contact::DryContactDoor<FakeProtocol>::stop_reverses_while_closing_;
#endif

        // An "action" event as well, when the action reached the opener (pulsed the button)
        void door_action(DoorAction action);

        FakeHost* host { nullptr };
        FakeHost* ratgdo_ { nullptr };
        FakePin tx { "tx" };
        FakePin open_pin { "open" };
        FakePin close_pin { "close" };
        FakePin* tx_pin_ { &tx };
        FakePin* discrete_open_pin_ { nullptr };
        FakePin* discrete_close_pin_ { nullptr };
        bool discrete_controls_ { false };
        // The limit switches as last read, for FakeHost::sync()
        bool open_switch { false };
        bool close_switch { false };
    };
#elif defined(PROTOCOL_SECPLUSV2)
    // Secplus2 with the members its door commands, command queue and sync use. transmit_packet()
    // stands in for Secplus2::transmit_packet(): it fails while the line is busy (a collision, or no
    // opener), and otherwise records the packet with the code Secplus2Door gives it.
    struct FakeProtocol : public secplus2::Secplus2Door<FakeProtocol>, public secplus2::Secplus2Receive<FakeProtocol>, public secplus2::Secplus2Ttc<FakeProtocol> {
        friend class secplus2::Secplus2Door<FakeProtocol>;
        friend class secplus2::Secplus2Receive<FakeProtocol>;
        friend class secplus2::Secplus2Ttc<FakeProtocol>;
        using secplus2::Secplus2Receive<FakeProtocol>::read_command;
        using Door = secplus2::Secplus2Door<FakeProtocol>;
        using Ttc = secplus2::Secplus2Ttc<FakeProtocol>;
        using Door::battery_received;
        using Door::BATTERY_REPORT_LAG_MS;
        using Door::BATTERY_SETTLED_MS;
        using Door::beam_received;
        using Door::BEAM_STATUS_LAG_MS;
        using Door::count_received;
        using Door::has_queued_packet;
        using Door::motor_on_received;
        using Door::queue_command;
        using Door::status_received;
        using Door::sync_pass;
        using Door::transmit_queued;
        // Secplus2Door's hooks, as Secplus2 forwards them
        bool packet_due(const secplus2::Command& cmd) { return this->ttc_send_due(cmd); }
        void packet_sent(const secplus2::Command& cmd) { this->ttc_packet_sent(cmd); }
        void queue_flushed() { this->ttc_queue_flushed(); }
        using Ttc::sync_ttc;
        using Ttc::ttc_received;

        // Secplus2::loop(): the send, then the oldest buffered packet read if the pass may read
        void loop_pass(uint32_t now)
        {
            const bool rx = !this->rx_waiting.empty();
            if (this->send_pass_(now, rx) && rx) {
                const secplus2::Command cmd = this->rx_waiting.front();
                this->rx_waiting.erase(this->rx_waiting.begin());
                if (this->rx_flood) {
                    this->rx_waiting.push_back(cmd);
                }
                this->handle_(cmd);
            }
        }
        // A packet from the opener: it waits behind any before it, and the loop runs at once
        void arrive(const secplus2::Command& cmd)
        {
            this->rx_waiting.push_back(cmd);
            this->loop_pass(millis());
        }
        // Secplus2::handle_command() for the reports the harness models; Door.sp2_arrive() refuses
        // any other type, so a packet the real code would handle is never counted by mistake
        void handle_(const secplus2::Command& cmd)
        {
            switch (cmd.type()) {
            case secplus2::CommandType::STATUS:
                this->status_received(cmd);
                break;
            case secplus2::CommandType::OPENINGS:
            case secplus2::CommandType::PAIRED_DEVICES:
                this->count_received(cmd);
                break;
            case secplus2::CommandType::BATTERY_STATUS:
                this->battery_received(cmd.byte1);
                break;
            case secplus2::CommandType::OBST_1:
                this->beam_received(cmd.byte2);
                break;
            case secplus2::CommandType::TTC_STATE:
            case secplus2::CommandType::TTC_LIMIT:
            case secplus2::CommandType::TTC_COUNTDOWN:
            case secplus2::CommandType::TTC_SET_LIMIT:
            case secplus2::CommandType::TTC_GET_STATE:
                this->ttc_received(cmd); // as Secplus2::handle_command() passes the rest on
                break;
            default:
                event("unhandled %s", secplus2::CommandType_to_string(cmd.type()));
                break;
            }
        }

        // An "action" event as well, before the packets
        void door_action(DoorAction action);

        bool transmit_packet(const secplus2::Command& p, uint32_t code)
        {
            if (this->line_busy) {
                return false;
            }
            event("tx %s nibble=%u byte1=%u byte2=%u code=%u", secplus2::CommandType_to_string(p.type()), p.nibble(), p.byte1, p.byte2,
                static_cast<unsigned>(code));
            return true;
        }
        uint32_t rolling_code() const { return this->rolling_code_; }
        void wake_loop() { }
        uint32_t loop_time() const { return millis(); }
        void increment_rolling_code_counter(int delta) { this->rolling_code_ += delta; }

        FakeHost* host { nullptr };
        FakeHost* ratgdo_ { nullptr };
        bool line_busy { false };
        std::vector<secplus2::Command> rx_waiting; // packets unread in the UART, oldest first
        bool rx_flood { false }; // each packet read is buffered again
        uint32_t rolling_code_ { 0 };

        // The packet reader's
        FakeUart uart_;
        secplus2::WirePacket rx_packet_ { };
        uint16_t rx_byte_count_ { 0 };
        uint32_t rx_msg_start_ { 0 };
        uint32_t rx_last_read_ { 0 };
        struct {
            uint8_t rx_reading_msg : 1;
        } flags_ { };
        void print_packet(const LogString*, const secplus2::WirePacket&) const { }
        // Not decoded: any command tells the caller that a packet was read
        optional<secplus2::Command> decode_packet(const secplus2::WirePacket& packet) const
        {
            packet_event(packet);
            return secplus2::Command { secplus2::CommandType::GET_STATUS };
        }
    };
#else
#error "no protocol selected"
#endif
    static_assert(DoorProtocolContract<FakeProtocol, FakeHost>, "The protocol's door class must provide every DoorControl hook (door_protocol.h)");

#ifdef RATGDO_USE_ENCODER
    // The real code's preference, with each save an event
    struct FakePreference : ESPPreferenceObject {
        FakePreference() = default;
        FakePreference(const ESPPreferenceObject& pref)
            : ESPPreferenceObject(pref)
        {
        }
        void save(const RATGDOEncoderSettings* s)
        {
            ESPPreferenceObject::save(s);
            event("save min=%d max=%d last=%d min_cal=%d max_cal=%d", s->min, s->max, s->last, s->min_calibrated,
                s->max_calibrated);
        }
    };
#endif

    struct Timer {
        static constexpr uint32_t ANONYMOUS = 0;
        uint32_t id;
        uint32_t due;
        uint32_t period; // 0 for a timeout
        uint64_t seq;
        std::function<void()> fn;
    };

    class FakeHost : public DoorControl<FakeHost> {
        friend class DoorControl<FakeHost>;
        friend class DoorEncoder<FakeHost>;
#if defined(PROTOCOL_SECPLUSV1) || defined(PROTOCOL_SECPLUSV2)
        friend struct SecplusSharedHooks; // the last press (secplus_door.h) and the encoder direction it learns (secplus_door_impl.h)
#endif
#ifdef PROTOCOL_SECPLUSV1
        friend class secplus1::Secplus1Door<FakeProtocol>; // its obstruction sources (secplus1_obstruction_impl.h)
#endif
#ifdef PROTOCOL_SECPLUSV2
        friend class secplus2::Secplus2Door<FakeProtocol>; // its press tracking (secplus2_press_impl.h)
#endif
#ifdef PROTOCOL_DRYCONTACT
        friend class dry_contact::DryContactDoor<FakeProtocol>; // its presses (dry_contact_presses_impl.h)
#endif

    public:
        using Protocol = FakeProtocol; // protocol_t (door_encoder.h)
        int stop_on_state { -1 }; // dc_stop_on_state()
#ifdef PROTOCOL_DRYCONTACT
        // DryContact::sync() without an encoder
        void sync()
        {
            this->protocol_.set_open_limit(this->protocol_.open_switch);
            this->protocol_.set_close_limit(this->protocol_.close_switch);
        }
#endif
        FakeHost()
        {
            this->protocol_.host = this;
            this->protocol_.ratgdo_ = this;
            this->door_state.subscribe([this](DoorState s) {
                // A new position calls this too, with the state unchanged
                if (s == this->last_state_event) {
                    return;
                }
                this->last_state_event = s;
                event("state %s", DoorState_to_string(s));
                // A subscriber that sends a Stop as the state is published, once
                if (static_cast<int>(s) == this->stop_on_state) {
                    this->stop_on_state = -1;
                    this->door_stop();
                }
            });
            this->obstruction_state.subscribe([](ObstructionState s) { event("obstruction %s", ObstructionState_to_string(s)); });
#ifdef PROTOCOL_SECPLUSV2
            // Seconds as published: -1 for unknown
            auto seconds_or_minus_one = [](uint16_t s) { return s == TTC_SECONDS_UNKNOWN ? -1 : static_cast<int>(s); };
            // The state text sensor, the limit sensor and the select
            this->ttc_state.subscribe([this](TtcState s) {
                event("publish ttc %s", LOG_STR_ARG(TtcStateLabels::get_log_str(s, TtcState::TTC_UNKNOWN)));
                this->select_event_(false);
            });
            this->ttc_limit.subscribe([this, seconds_or_minus_one](uint16_t s) {
                event("publish limit %d", seconds_or_minus_one(s));
                this->select_event_(true);
            });
            // The hub's countdown, and "Auto close at" from the test's clock
            this->ttc_countdown.subscribe([this, seconds_or_minus_one](uint16_t s) {
                event("publish countdown %d", seconds_or_minus_one(s));
                char text[TTC_CLOSE_AT_TEXT_SIZE];
                if (ttc_close_at_update(this->close_at_epoch_, s, this->clock_now_(), text)) {
                    event("publish close_at %s", text[0] == '\0' ? "unknown" : text);
                }
            });
#endif
#ifdef RATGDO_USE_ENCODER
            this->encoder_sensor_ = &this->sensor_;
            this->encoder_.set_first_update();
#endif
        }

#ifdef PROTOCOL_SECPLUSV2
        // As publish_ttc_limit_option() decides, with select_shown_ for the select's active index
        void select_event_(bool always)
        {
            const size_t i = ttc_limit_option_to_publish(*this->ttc_state, *this->ttc_limit, this->select_shown_, always);
            if (i == TTC_LIMIT_OPTION_NONE) {
                return;
            }
            this->select_shown_ = i;
            if (i == TTC_LIMIT_OPTION_OTHER) {
                event("publish select Other");
            } else {
                event("publish select %u", static_cast<unsigned>(ttc_limit_option_seconds(i) / 60));
            }
        }
        optional<size_t> select_shown_ { }; // none until the first publish
        uint32_t close_at_epoch_ { 0 };
        // UTC epoch seconds, moving with the test's time; 0 until dc_set_clock()
        uint32_t clock_epoch_ { 0 };
        uint32_t clock_set_ms_ { 0 };
        time_t clock_now_() const { return this->clock_epoch_ == 0 ? 0 : this->clock_epoch_ + (millis() - this->clock_set_ms_) / 1000; }
#endif

        // Members DoorControl reaches through host_(), as in RATGDOComponent
        float full_move_start { -1 }; // When the move under way left an end; -1: it did not start at one; 0: the next move's start may be missed
        single_observable<float> opening_duration { 0 };
        single_observable<float> closing_duration { 0 };
#ifdef RATGDO_USE_CLOSING_DELAY
        single_observable<uint32_t> closing_delay { 0 };
#endif
        observable<DoorState, 1> door_state { DoorState::UNKNOWN };
        // What the obstruction sensor shows; each change is an "obstruction" event
        single_observable<ObstructionState> obstruction_state { ObstructionState::UNKNOWN };
#ifdef PROTOCOL_SECPLUSV2
        // What a Security+ 2.0 sync asks for
        single_observable<BatteryState> battery_state { BatteryState::UNKNOWN };
        single_observable<uint16_t> openings { 0 };
        single_observable<uint8_t> paired_total { PAIRED_DEVICES_UNKNOWN };
        single_observable<uint8_t> paired_remotes { PAIRED_DEVICES_UNKNOWN };
        single_observable<uint8_t> paired_keypads { PAIRED_DEVICES_UNKNOWN };
        single_observable<uint8_t> paired_wall_controls { PAIRED_DEVICES_UNKNOWN };
        single_observable<uint8_t> paired_accessories { PAIRED_DEVICES_UNKNOWN };
        // As RATGDOComponent shows them: a light or lock toggle is sent as the state it shows
        single_observable<LightState> light_state { LightState::UNKNOWN };
        single_observable<LockState> lock_state { LockState::UNKNOWN };
        // A CommandQueue on its own, for test_command_queue.py
        secplus2::CommandQueue queue;
        single_observable<TtcState> ttc_state { TtcState::TTC_UNKNOWN };
        single_observable<uint16_t> ttc_limit { TTC_SECONDS_UNKNOWN };
        single_observable<uint16_t> ttc_countdown { TTC_SECONDS_UNKNOWN };
#endif
        DoorState last_state_event { DoorState::UNKNOWN };
        companion_value<float, decltype(door_state)> door_position { DOOR_POSITION_UNKNOWN, door_state };
        single_observable<DoorActionDelayed, false> door_action_delayed { DoorActionDelayed::NO };
#ifdef RATGDO_USE_ENCODER
        single_observable<ManuallyOperatedState, false> manually_operated_state { ManuallyOperatedState::NO };
#endif
        uint32_t door_start_moving { 0 };
        float door_start_position { DOOR_POSITION_UNKNOWN };
        float door_move_delta { DOOR_DELTA_UNKNOWN };
        single_observable<MotorState> motor_state { MotorState::UNKNOWN };
        single_observable<ButtonState> button_state { ButtonState::UNKNOWN };
        DoorPending door_pending_ { DoorPending::NONE };
#ifdef PROTOCOL_SECPLUSV1
        uint16_t obstruction_opener_ms_ { 0 };
#endif
#ifdef PROTOCOL_DRYCONTACT
        uint16_t wall_button_ms_ { 0 };
        // The receive pin on the control line, read by read_wall_button()
        esphome::InternalGPIOPin control_line_ { };
        esphome::InternalGPIOPin* input_gdo_pin_ { &control_line_ };
#endif
        float door_pending_position_ { 0 };
        uint16_t position_sync_remaining_ { 0 };

        Protocol protocol_ { };

        struct {
            uint8_t obstruction_sensor_detected : 1;
            uint8_t move_to_position : 1;
            uint8_t status_read_armed : 1;
#ifdef PROTOCOL_SECPLUSV1
            uint8_t obstruction_pin : 1;
            uint8_t obstruction_opener : 1;
#endif
#ifdef PROTOCOL_DRYCONTACT
            uint8_t wall_button_pending : 1;
            uint8_t wall_button_held_over : 1;
#endif
#ifdef RATGDO_USE_ENCODER
            uint8_t dropped_past_end : 2;
#endif
        } flags_ { 0 };

#ifdef RATGDO_USE_ENCODER
        sensor::Sensor sensor_ { };
        sensor::Sensor* encoder_sensor_ { nullptr };
        FakePreference encoder_pref_ { };
        EncoderTracker encoder_ { };
        DoorState protocol_door_state_ { DoorState::UNKNOWN };
        DoorState encoder_door_state_ { DoorState::UNKNOWN };
        uint32_t encoder_motion_onset_ms_ { 0 };
#endif

        // Scheduler: a timeout or interval with an ID replaces the earlier one with that ID
        void set_timeout(uint32_t id, uint32_t ms, std::function<void()>&& fn)
        {
            this->cancel_timeout(id);
            this->timers_.push_back(Timer { id, g_now + ms, 0, this->seq_++, std::move(fn) });
        }
        void set_timeout(uint32_t ms, std::function<void()>&& fn)
        {
            this->timers_.push_back(Timer { Timer::ANONYMOUS, g_now + ms, 0, this->seq_++, std::move(fn) });
        }
        void set_interval(uint32_t id, uint32_t ms, std::function<void()>&& fn)
        {
            this->cancel_timeout(id);
            this->timers_.push_back(Timer { id, g_now + ms, ms, this->seq_++, std::move(fn) });
        }
        bool cancel_interval(uint32_t id) { return this->cancel_timeout(id); }
        bool cancel_timeout(uint32_t id)
        {
            for (auto it = this->timers_.begin(); it != this->timers_.end(); ++it) {
                if (it->id == id) {
                    this->timers_.erase(it);
                    return true;
                }
            }
            return false;
        }
        // -1 for a name no timer has, so a misspelled name cannot pass as "not pending"
        int timer_pending(const char* name) const
        {
            const std::string wanted(name);
            bool known = false;
            for (uint32_t id = TIMEOUT_DOOR_QUERY_STATE; id < TIMER_ID_END; id++) {
                known = known || wanted == timer_name(id);
            }
            if (!known) {
                return -1;
            }
            return std::any_of(this->timers_.begin(), this->timers_.end(),
                [&wanted](const Timer& t) { return wanted == timer_name(t.id); });
        }

        void advance(uint32_t ms)
        {
            const uint32_t target = g_now + ms;
            for (;;) {
                auto next = std::min_element(this->timers_.begin(), this->timers_.end(),
                    [](const Timer& a, const Timer& b) { return std::tie(a.due, a.seq) < std::tie(b.due, b.seq); });
#ifdef PROTOCOL_SECPLUSV2
                // Secplus2::loop() runs every millisecond while a packet is queued, the first time
                // at once: queueing wakes it. It is the only place a packet is sent
                if ((this->protocol_.has_queued_packet() || !this->protocol_.rx_waiting.empty()) && g_now < target
                    && (next == this->timers_.end() || g_now + 1 < next->due)) {
                    this->protocol_.loop_pass(millis());
                    g_now++;
                    continue;
                }
#endif
                if (next == this->timers_.end() || next->due > target) {
                    break;
                }
                g_now = next->due;
                if (next->period != 0) {
                    // An interval stays queued; its callback may cancel it, so run a copy.
                    // Interval ticks are not events: they would bury the trace.
                    next->due += next->period;
                    next->seq = this->seq_++;
                    auto fn = next->fn;
                    fn();
                    continue;
                }
                Timer t = std::move(*next);
                this->timers_.erase(next);
                event("timer %s", timer_name(t.id));
                t.fn();
            }
            g_now = target;
        }

        // A main loop late by ms: the clock jumps, then every timer due by then runs at that late
        // time, in the order they were due, as ESPHome's scheduler runs them once the loop is back
        void stall(uint32_t ms)
        {
            g_now += ms;
            for (;;) {
                auto next = std::min_element(this->timers_.begin(), this->timers_.end(),
                    [](const Timer& a, const Timer& b) { return std::tie(a.due, a.seq) < std::tie(b.due, b.seq); });
                if (next == this->timers_.end() || next->due > g_now) {
                    break;
                }
                if (next->period != 0) {
                    next->due += next->period;
                    next->seq = this->seq_++;
                    auto fn = next->fn;
                    fn();
                    continue;
                }
                Timer t = std::move(*next);
                this->timers_.erase(next);
                event("timer %s", timer_name(t.id));
                t.fn();
            }
        }

        // What DoorControl asks DoorEncoder, for test_door_encoder.py
        using DoorEncoder<FakeHost>::report_received_;
        using DoorEncoder<FakeHost>::move_times_;
        using DoorEncoder<FakeHost>::position_measured_;
        using DoorEncoder<FakeHost>::stop_wait_ms_;
        using DoorEncoder<FakeHost>::press_sent_;
        using DoorEncoder<FakeHost>::position_stop_sent_;
        using DoorEncoder<FakeHost>::stop_called_off_;
        using DoorEncoder<FakeHost>::move_starting_;
        using DoorEncoder<FakeHost>::show_arrived_;

        // The other states a Security+ 2.0 STATUS packet carries
        using DoorControl<FakeHost>::received;
        void received(LightState s)
        {
            event("received light %s", LightState_to_string(s));
#ifdef PROTOCOL_SECPLUSV2
            this->light_state = s;
#endif
        }
        void received(LockState s)
        {
            event("received lock %s", LockState_to_string(s));
#ifdef PROTOCOL_SECPLUSV2
            this->lock_state = s;
#endif
        }
        // A "received" event as well, before DoorControl handles it
        void received(ObstructionState s)
        {
            event("received obstruction %s", ObstructionState_to_string(s));
            DoorControl<FakeHost>::received(s);
        }
        void received(LearnState s) { event("received learn %s", LearnState_to_string(s)); }
        void received(ButtonState s)
        {
            event("received button %s", ButtonState_to_string(s));
            this->button_state = s;
        }
        void received(MotionState s) { event("received motion %s", MotionState_to_string(s)); }
#ifdef PROTOCOL_SECPLUSV2
        // As RATGDOComponent stores them
        void received(Openings o)
        {
            if (o.flag == 0 || *this->openings != 0) {
                this->openings = o.count;
            }
        }
        void received(TtcState s)
        {
            event("received ttc %s", LOG_STR_ARG(TtcStateLabels::get_log_str(s, TtcState::TTC_UNKNOWN)));
            this->ttc_state = s;
        }
        void received(BatteryState s)
        {
            event("received battery %s", BatteryState_to_string(s));
            this->battery_state = s;
        }
        void received(TtcLimit l) { this->ttc_limit = l.seconds; }
        void received(TtcCountdown c) { this->ttc_countdown = c.seconds; }
        void received(PairedDeviceCount pdc)
        {
            const std::array counts { &this->paired_total, &this->paired_remotes, &this->paired_keypads,
                &this->paired_wall_controls, &this->paired_accessories };
            const auto i = static_cast<size_t>(pdc.kind);
            if (i < counts.size()) {
                *counts[i] = pdc.count;
            }
        }
#endif

        // RATGDOComponent helpers DoorControl calls
        void query_status()
        {
            event("query_status");
#ifdef PROTOCOL_SECPLUSV2
            this->protocol_.query_status(); // as Secplus2 does: a GET_STATUS packet
#endif
        }
        void query_openings() { }

    private:
        std::vector<Timer> timers_;
        uint64_t seq_ { 0 };
    };

#ifdef PROTOCOL_DRYCONTACT
    void FakeProtocol::door_action(DoorAction action)
    {
        const size_t before = g_events.size();
        dry_contact::DryContactDoor<FakeProtocol>::door_action(action);
        if (g_events.find(" pin tx 1\n", before) != std::string::npos) {
            event("action %s", DoorAction_to_string(action));
        }
    }
#elif defined(PROTOCOL_SECPLUSV2)
    void FakeProtocol::door_action(DoorAction action)
    {
        // Named as it goes out: a Close queues as CLOSE, and DoorControl sends its TOGGLE fallback
        // when no obstruction sensor is detected, except for a move to a position (door_press_due())
        const bool toggles = action == DoorAction::CLOSE && !this->host->flags_.obstruction_sensor_detected
            && !this->host->flags_.move_to_position;
        event("action %s", DoorAction_to_string(toggles ? DoorAction::TOGGLE : action));
        secplus2::Secplus2Door<FakeProtocol>::door_action(action);
    }
#endif

} // namespace ratgdo
} // namespace esphome

#define RATGDO_DOOR_CONTROL_IMPL
namespace esphome::ratgdo {
using namespace scheduler_ids;
}
#include "door_control_impl.h"
#define RATGDO_DOOR_ENCODER_IMPL
#include "door_encoder_impl.h"

namespace esphome::ratgdo {
template class DoorControl<FakeHost>;
template class DoorEncoder<FakeHost>;
}

#ifdef PROTOCOL_DRYCONTACT
#define RATGDO_DRY_CONTACT_DOOR_IMPL
#include "dry_contact_door_impl.h"
#define RATGDO_DRY_CONTACT_PRESSES_IMPL
#include "dry_contact_presses_impl.h"

namespace esphome::ratgdo::dry_contact {
template class DryContactDoor<FakeProtocol>;
}
#endif

#if defined(PROTOCOL_SECPLUSV1) || defined(PROTOCOL_SECPLUSV2)
#define RATGDO_SECPLUS_DOOR_IMPL
#include "secplus_door_impl.h"
#endif

#ifdef PROTOCOL_SECPLUSV2
#define RATGDO_SECPLUS2_COMMAND_QUEUE_IMPL
#include "secplus2_command_queue_impl.h"
#define RATGDO_SECPLUS2_RECEIVE_IMPL
#include "secplus2_receive_impl.h"
#define RATGDO_SECPLUS2_DOOR_IMPL
#include "secplus2_door_impl.h"
#define RATGDO_SECPLUS2_TTC_IMPL
#include "secplus2_ttc_impl.h"
#define RATGDO_SECPLUS2_PRESS_IMPL
#include "secplus2_press_impl.h"

namespace esphome::ratgdo::secplus2 {
template class Secplus2Door<FakeProtocol>;
template class Secplus2Receive<FakeProtocol>;
template class Secplus2Ttc<FakeProtocol>;
}
#endif

#ifdef PROTOCOL_SECPLUSV1
#define RATGDO_SECPLUS1_RECEIVE_IMPL
#ifdef ECHO_HANDLING
#define USE_ESP8266
#endif
#include "secplus1_receive_impl.h"
#undef USE_ESP8266
#define RATGDO_SECPLUS1_DOOR_IMPL
#include "secplus1_door_impl.h"
#define RATGDO_SECPLUS1_OBSTRUCTION_IMPL
#include "secplus1_obstruction_impl.h"

#define RATGDO_SECPLUS1_TRANSMIT_IMPL
#include "secplus1_transmit_impl.h"

namespace esphome::ratgdo::secplus1 {
template class Secplus1Door<FakeProtocol>;
template class Secplus1Receive<FakeProtocol>;
template class Secplus1Transmit<FakeProtocol>;
}
#endif

using esphome::ratgdo::DoorState;
using esphome::ratgdo::FakeHost;

extern "C" {

FakeHost* dc_new()
{
    esphome::g_now = 1000;
    esphome::g_events.clear();
    return new FakeHost();
}

void dc_free(FakeHost* h) { delete h; }

const char* dc_events()
{
    static std::string out;
    out = esphome::g_events;
    esphome::g_events.clear();
    return out.c_str();
}

// What DoorControl asks DoorEncoder, on a board with an encoder or without
int de_report_received(FakeHost* h, int state) { return h->report_received_(static_cast<DoorState>(state)); }
uint32_t de_move_began(FakeHost* h, uint32_t now) { return h->move_times_(now).began_ms; }
uint32_t de_move_arrived(FakeHost* h, uint32_t now) { return h->move_times_(now).arrived_ms; }
int de_position_measured(FakeHost* h) { return h->position_measured_(); }
uint32_t de_stop_wait_ms(FakeHost* h, uint32_t answer_ms) { return h->stop_wait_ms_(answer_ms); }
void de_press_sent(FakeHost* h, int action) { h->press_sent_(static_cast<esphome::ratgdo::DoorAction>(action)); }
void de_position_stop_sent(FakeHost* h) { h->position_stop_sent_(); }
void de_stop_called_off(FakeHost* h) { h->stop_called_off_(); }
int de_move_starting(FakeHost* h) { return h->move_starting_(); }
void de_show_arrived(FakeHost* h) { h->show_arrived_(); }
// The encoder's part of DryContact::sync()
int de_sync(FakeHost* h) { return h->encoder_sync(); }
void de_set_pending(FakeHost* h, int pending) { h->door_pending_ = static_cast<esphome::ratgdo::DoorPending>(pending); }

uint32_t dc_now() { return esphome::g_now; }
void dc_advance(FakeHost* h, uint32_t ms) { h->advance(ms); }
void dc_stall(FakeHost* h, uint32_t ms) { h->stall(ms); }
// Sets the clock, for a test near the millis() rollover; the timers are not moved, so set it
// before any are queued. On Security+ 1.0 the last byte read and sent move with it, to 1 s
// before, as on a bus that has been running
void dc_set_now(FakeHost* h, uint32_t now)
{
    esphome::g_now = now;
#ifdef PROTOCOL_SECPLUSV1
    h->protocol_.last_rx_ = now - 1000;
    h->protocol_.last_tx_ = now - 1000;
#endif
}
int dc_timer_pending(FakeHost* h, const char* name) { return h->timer_pending(name); }

// The log name of value in the ENUM or ENUM_SPARSE enum called type, or nullptr for a type not
// listed here; DoorState names by value let Python read the enum order instead of copying it
const char* dc_enum_name(const char* type, int value)
{
    using namespace esphome::ratgdo;
#define DC_ENUM_NAME(T)                              \
    if (std::strcmp(type, #T) == 0) {                \
        return T##_to_string(static_cast<T>(value)); \
    }
    DC_ENUM_NAME(DoorState)
    DC_ENUM_NAME(DoorActionDelayed)
    DC_ENUM_NAME(LightState)
    DC_ENUM_NAME(LockState)
    DC_ENUM_NAME(MotionState)
    DC_ENUM_NAME(ObstructionState)
    DC_ENUM_NAME(MotorState)
    DC_ENUM_NAME(ManuallyOperatedState)
    DC_ENUM_NAME(ButtonState)
    DC_ENUM_NAME(LearnState)
    DC_ENUM_NAME(PairedDevice)
    DC_ENUM_NAME(LightAction)
    DC_ENUM_NAME(LockAction)
    DC_ENUM_NAME(DoorAction)
    DC_ENUM_NAME(BatteryState)
    DC_ENUM_NAME(TtcState)
#ifdef PROTOCOL_SECPLUSV1
    DC_ENUM_NAME(secplus1::CommandType)
#endif
#ifdef PROTOCOL_SECPLUSV2
    DC_ENUM_NAME(secplus2::CommandType)
#endif
#undef DC_ENUM_NAME
    return nullptr;
}
int dc_state(FakeHost* h) { return static_cast<int>(*h->door_state); }
float dc_position(FakeHost* h) { return *h->door_position; }
// RATGDOComponent's door_state and door_position: two subscribers of the state read the position, which
// goes through positions[0..n). calls and seen: per subscriber, how often it ran and what it read last
void dc_position_subscribers(const float* positions, int n, int* calls, float* seen)
{
    using namespace esphome::ratgdo;
    observable<DoorState, 2> state { DoorState::UNKNOWN };
    companion_value<float, decltype(state)> position { DOOR_POSITION_UNKNOWN, state };
    struct Reader {
        const decltype(position)& shown;
        int calls;
        float seen;
    } readers[] { { position, 0, 0 }, { position, 0, 0 } };
    for (Reader& reader : readers) {
        state.subscribe([r = &reader](DoorState) { r->calls++; r->seen = *r->shown; });
    }
    for (int i = 0; i < n; i++) {
        position = positions[i];
    }
    for (int i = 0; i < 2; i++) {
        calls[i] = readers[i].calls;
        seen[i] = readers[i].seen;
    }
}
// The motor sensor: 1 while it shows the motor on
int dc_motor_on(FakeHost* h) { return *h->motor_state == esphome::ratgdo::MotorState::ON; }
void dc_set_durations(FakeHost* h, float opening, float closing)
{
    h->opening_duration = opening;
    h->closing_duration = closing;
}
#ifdef RATGDO_USE_CLOSING_DELAY
void dc_set_closing_delay(FakeHost* h, uint32_t seconds) { h->closing_delay = seconds; }
#endif
void dc_set_obstruction_detected(FakeHost* h, int detected) { h->flags_.obstruction_sensor_detected = detected; }
float dc_duration(FakeHost* h, int closing) { return closing ? *h->closing_duration : *h->opening_duration; }

// Commands, as the cover and button entities call them
void dc_open(FakeHost* h) { h->door_open(); }
void dc_close(FakeHost* h) { h->door_close(); }
void dc_stop(FakeHost* h) { h->door_stop(); }
// Send a Stop from within the next publish of this door state
void dc_stop_on_state(FakeHost* h, int state) { h->stop_on_state = state; }
void dc_toggle(FakeHost* h) { h->door_toggle(); }
// The cover restores its saved position at boot, before any report
void dc_restore_position(FakeHost* h, float position) { h->door_position_restored(position); }
void dc_move_to_position(FakeHost* h, float position) { h->door_move_to_position(position); }

// to_BatteryState() on a byte from the bus, with def as the value for anything unknown
int dc_to_battery_state(int value, int def)
{
    using esphome::ratgdo::BatteryState;
    return static_cast<int>(esphome::ratgdo::to_BatteryState(static_cast<uint8_t>(value), static_cast<BatteryState>(def)));
}
// to_TtcState() on a TTC_STATE byte1, the same way
int dc_to_ttc_state(int value, int def)
{
    using esphome::ratgdo::TtcState;
    return static_cast<int>(esphome::ratgdo::to_TtcState(static_cast<uint8_t>(value), static_cast<TtcState>(def)));
}

// A door state the protocol reports
void dc_received(FakeHost* h, int state)
{
    h->received(static_cast<DoorState>(state));
}
// A beam pin reading, as obstruction_loop() passes it on; on dry contact a broken one comes once the
// beam has been missing long enough to count as the opener's reversal
void dc_pin_obstruction(FakeHost* h, int obstructed)
{
#ifdef PROTOCOL_DRYCONTACT
    using esphome::ratgdo::FakeProtocol;
    if (obstructed && h->protocol_.blocked_ms_ != FakeProtocol::BREAK_COUNTED) {
        h->protocol_.blocked_ms_ = FakeProtocol::REVERSAL_BREAK_MS;
    }
#endif
    h->pin_obstruction(obstructed);
}
// One obstruction check, as obstruction_loop() makes it every 50 ms: line_high is what the line
// reads when no pulse came. Whether the sensor read asleep
int dc_obstruction_check(FakeHost* h, uint32_t pulses, uint32_t elapsed_ms, int awake, int line_high)
{
    return h->obstruction_check(pulses, elapsed_ms, awake, esphome::millis(), [line_high]() { return line_high != 0; });
}
// The obstruction state shown
const char* dc_obstruction(FakeHost* h) { return ObstructionState_to_string(*h->obstruction_state); }

#ifndef PROTOCOL_DRYCONTACT
// A byte the UART received, waiting to be read
void dc_uart_rx(FakeHost* h, int byte) { h->protocol_.uart_.rx.push_back(static_cast<uint8_t>(byte)); }
int dc_uart_unread(FakeHost* h) { return h->protocol_.uart_.available(); }
// One read_command() call: whether it returned a command
int dc_read_command(FakeHost* h) { return h->protocol_.read_command().has_value(); }
#endif

#ifdef PROTOCOL_SECPLUSV1
#ifdef ECHO_HANDLING
// What Secplus1::transmit_byte() leaves behind: byte was sent, with the bytes now unread ahead of its echo
void dc_sp1_expect_echo(FakeHost* h, int byte)
{
    const int waiting = h->protocol_.uart_.available();
    h->protocol_.echo_after_ = waiting > UINT8_MAX ? UINT8_MAX : waiting;
    const bool query = byte == 0x38 || byte == 0x39 || byte == 0x3A;
    h->protocol_.echo_byte_ = query ? 0 : static_cast<uint8_t>(byte);
}
#endif
// A QUERY_DOOR_STATUS response from a Security+ 1.0 opener
void dc_sp1_status(FakeHost* h, int resp) { h->protocol_.door_status_received(static_cast<uint8_t>(resp)); }
void dc_sp1_set_0x37_panel(FakeHost* h, int on) { h->protocol_.flags_.is_0x37_panel = on; }
// How long the opener's OBSTRUCTED answer to 0x39 counts without a new one
uint32_t dc_sp1_opener_fresh_ms() { return esphome::ratgdo::FakeProtocol::OPENER_FRESH_MS; }
int dc_sp1_door_moving(FakeHost* h) { return h->protocol_.flags_.door_moving; }
// A command read from the bus: a request byte and, for the queries, the opener's response
void dc_sp1_rx(FakeHost* h, int req, int resp)
{
    h->protocol_.handle_command(esphome::ratgdo::secplus1::RxCommand {
        esphome::ratgdo::secplus1::to_CommandType(static_cast<uint8_t>(req), esphome::ratgdo::secplus1::CommandType::UNKNOWN),
        static_cast<uint8_t>(resp) });
}
// A light command, as the light entity sends it: 0 off, 1 on, 2 toggle
void dc_light(FakeHost* h, int action) { h->protocol_.light_action(static_cast<esphome::ratgdo::LightAction>(action)); }
// to_CommandType() on a request byte, with def as the value for anything unknown
int dc_sp1_to_command_type(int value, int def)
{
    using esphome::ratgdo::secplus1::CommandType;
    return static_cast<int>(esphome::ratgdo::secplus1::to_CommandType(static_cast<uint8_t>(value), static_cast<CommandType>(def)));
}
// What sync() does after boot
void dc_sp1_start_wall_panel_search(FakeHost* h) { h->protocol_.start_wall_panel_search(); }
int dc_sp1_emulating(FakeHost* h)
{
    return h->protocol_.wall_panel_emulation_state_ == esphome::ratgdo::secplus1::WallPanelEmulationState::RUNNING;
}
// A lock command, as RATGDOComponent sends it: 0 unlock, 1 lock, 2 toggle
void dc_sp1_lock(FakeHost* h, int action) { h->protocol_.lock_action(static_cast<esphome::ratgdo::LockAction>(action)); }
// Secplus1Transmit::toggle_lock(), what lock_action() calls to change the lock
void dc_sp1_toggle_lock(FakeHost* h) { h->protocol_.toggle_lock(); }
// ms of Secplus1::loop() with no bytes read: each millisecond it sends the earliest due byte if one
// may go out, then time moves on. busy: other traffic keeps arriving, so nothing may be sent
void dc_sp1_run(FakeHost* h, uint32_t ms, int busy)
{
    for (uint32_t i = 0; i < ms; i++) {
        if (busy) {
            h->protocol_.last_rx_ = esphome::millis();
        }
        h->protocol_.transmit_if_due();
        h->protocol_.light_loop();
        h->advance(1);
    }
}
#endif

#ifdef PROTOCOL_SECPLUSV2
// A STATUS packet from the opener
static esphome::ratgdo::secplus2::Command sp2_status_(int nibble, int byte1, int byte2)
{
    using namespace esphome::ratgdo::secplus2;
    return Command(CommandType::STATUS, static_cast<uint8_t>(nibble), static_cast<uint8_t>(byte1), static_cast<uint8_t>(byte2));
}
void dc_sp2_status(FakeHost* h, int nibble, int byte1, int byte2) { h->protocol_.arrive(sp2_status_(nibble, byte1, byte2)); }
// A STATUS that arrives but waits unread in the UART until a loop pass reads it; the beam is clear
void dc_sp2_buffer_status(FakeHost* h, int nibble) { h->protocol_.rx_waiting.push_back(sp2_status_(nibble, 0x40, 0)); }
// Reception that never pauses: the buffered STATUS comes again as each one is read
void dc_sp2_rx_flood(FakeHost* h, int on)
{
    h->protocol_.rx_flood = on;
    if (!on) {
        h->protocol_.rx_waiting.clear();
    }
}
// to_CommandType() on a 12 bit command from the bus, with def as the value for anything unknown
int dc_sp2_to_command_type(int value, int def)
{
    using esphome::ratgdo::secplus2::CommandType;
    return static_cast<int>(esphome::ratgdo::secplus2::to_CommandType(static_cast<uint16_t>(value), static_cast<CommandType>(def)));
}
// The value of a constant the tests use, from the real enums (door.py SP2_CONSTANTS); -1 if unknown
int dc_const(const char* name)
{
    using namespace esphome::ratgdo;
    using namespace esphome::ratgdo::secplus2;
    struct Named {
        const char* name;
        int value;
    };
    static const Named NAMED[] = {
        { "GET_STATUS", static_cast<int>(CommandType::GET_STATUS) },
        { "LEARN", static_cast<int>(CommandType::LEARN) },
        { "LOCK", static_cast<int>(CommandType::LOCK) },
        { "DOOR_ACTION", static_cast<int>(CommandType::DOOR_ACTION) },
        { "LIGHT", static_cast<int>(CommandType::LIGHT) },
        { "GET_PAIRED_DEVICES", static_cast<int>(CommandType::GET_PAIRED_DEVICES) },
        { "CLEAR_PAIRED_DEVICES", static_cast<int>(CommandType::CLEAR_PAIRED_DEVICES) },
        { "TTC_SET_LIMIT", static_cast<int>(CommandType::TTC_SET_LIMIT) },
        { "GET_BATTERY", static_cast<int>(CommandType::GET_BATTERY) },
        { "BATTERY_STATUS", static_cast<int>(CommandType::BATTERY_STATUS) },
        { "OBST_1", static_cast<int>(CommandType::OBST_1) },
        { "GET_OPENINGS", static_cast<int>(CommandType::GET_OPENINGS) },
        { "TTC_GET_STATE", static_cast<int>(CommandType::TTC_GET_STATE) },
        { "TTC_ACTION", static_cast<int>(CommandType::TTC_ACTION) },
        { "TTC_STATE", static_cast<int>(CommandType::TTC_STATE) },
        { "TTC_WALL_CONTROL_ACK", static_cast<int>(TTC_WALL_CONTROL_ACK) },
        { "TTC_RELAYED_QUERY_MS", static_cast<int>(TTC_RELAYED_QUERY_MS) },
        { "BATTERY_REPORT_LAG_MS", static_cast<int>(FakeProtocol::BATTERY_REPORT_LAG_MS) },
        { "BATTERY_SETTLED_MS", static_cast<int>(FakeProtocol::BATTERY_SETTLED_MS) },
        { "BEAM_STATUS_LAG_MS", static_cast<int>(FakeProtocol::BEAM_STATUS_LAG_MS) },
        { "TTC_ANSWER_DELAY_MS", static_cast<int>(TTC_ANSWER_DELAY_MS) },
        { "TTC_COUNTING_CHECK_MS", static_cast<int>(TTC_COUNTING_CHECK_MS) },
        { "TTC_COUNTDOWN_RECENT_MS", static_cast<int>(TTC_COUNTDOWN_RECENT_MS) },
        { "TTC_READ_BACK_MS", static_cast<int>(TTC_READ_BACK_MS) },
        { "TTC_CLOSE_AT_RESYNC_S", static_cast<int>(TTC_CLOSE_AT_RESYNC_S) },
        { "TTC_COUNT_S_NUM", static_cast<int>(TTC_COUNT_S_NUM) },
        { "TTC_COUNT_S_DEN", static_cast<int>(TTC_COUNT_S_DEN) },
        { "TX_MIN_GAP_MS", static_cast<int>(FakeProtocol::TX_MIN_GAP_MS) },
        { "TTC_LIMIT", static_cast<int>(CommandType::TTC_LIMIT) },
        { "TTC_COUNTDOWN", static_cast<int>(CommandType::TTC_COUNTDOWN) },
        { "TTC_ENABLED_COUNTING", static_cast<int>(TtcState::TTC_ENABLED_COUNTING) },
        { "TTC_DISABLED", static_cast<int>(TtcState::TTC_DISABLED) },
        { "TTC_ENABLED_HOLDING", static_cast<int>(TtcState::TTC_ENABLED_HOLDING) },
        { "TTC_ENABLED_READY", static_cast<int>(TtcState::TTC_ENABLED_READY) },
        { "TTC_INITIALIZING_ENABLED", static_cast<int>(TtcState::TTC_INITIALIZING_ENABLED) },
        { "TTC_INITIALIZING_DISABLED", static_cast<int>(TtcState::TTC_INITIALIZING_DISABLED) },
        { "TTC_CLOSING_ALERT", static_cast<int>(TtcState::TTC_CLOSING_ALERT) },
        { "CLOSE", static_cast<int>(DoorAction::CLOSE) },
        { "OPEN", static_cast<int>(DoorAction::OPEN) },
        { "TOGGLE", static_cast<int>(DoorAction::TOGGLE) },
        { "STOP", static_cast<int>(DoorAction::STOP) },
        { "OFF", static_cast<int>(LightAction::OFF) },
        { "ON", static_cast<int>(LightAction::ON) },
    };
    for (const auto& n : NAMED) {
        if (std::strcmp(n.name, name) == 0) {
            return n.value;
        }
    }
    return -1;
}
// A MOTOR_ON packet from the opener, as Secplus2 handles it
void dc_sp2_motor_on(FakeHost* h)
{
    h->motor_state = esphome::ratgdo::MotorState::ON;
    h->protocol_.motor_on_received();
}
// ttc_countdown_shown(): 1 when the hub shows this countdown in this TtcState
int dc_ttc_countdown_shown(int state, int seconds)
{
    return esphome::ratgdo::ttc_countdown_shown(static_cast<esphome::ratgdo::TtcState>(state), static_cast<uint16_t>(seconds));
}
// The time component's clock, in UTC epoch seconds (0: not set); it moves with the test's time
void dc_set_clock(FakeHost* h, uint32_t epoch)
{
    h->clock_epoch_ = epoch;
    h->clock_set_ms_ = esphome::millis();
}
// The line is busy: packets wait until dc_sp2_transmit()
void dc_sp2_line_busy(FakeHost* h, int busy) { h->protocol_.line_busy = busy; }
// What Secplus2::loop() does while a packet is queued
void dc_sp2_transmit(FakeHost* h)
{
    h->protocol_.loop_pass(esphome::millis());
}
// A Command from the values ctypes passes, by its CommandType value
static esphome::ratgdo::secplus2::Command sp2_command_(int type, int nibble, int byte1, int byte2)
{
    using namespace esphome::ratgdo::secplus2;
    return Command(static_cast<CommandType>(type), static_cast<uint8_t>(nibble), static_cast<uint8_t>(byte1),
        static_cast<uint8_t>(byte2));
}
// RATGDOComponent's light and lock calls: the state shown first (a toggle flips it), then
// Secplus2Door's light_action() or lock_action(), one packet each
void dc_light(FakeHost* h, int action)
{
    using namespace esphome::ratgdo;
    const auto a = static_cast<LightAction>(action);
    h->light_state = a == LightAction::TOGGLE ? light_state_toggle(*h->light_state) : static_cast<LightState>(action);
    h->protocol_.light_action(a);
}
void dc_sp2_lock(FakeHost* h, int action)
{
    using namespace esphome::ratgdo;
    const auto a = static_cast<LockAction>(action);
    h->lock_state = a == LockAction::TOGGLE ? lock_state_toggle(*h->lock_state) : static_cast<LockState>(action);
    h->protocol_.lock_action(a);
}
void dc_sp2_query_status(FakeHost* h) { h->protocol_.query_status(); }
// Moves the rolling code on, as Secplus2's rolling code setter can
void dc_sp2_advance_code(FakeHost* h, int delta) { h->protocol_.increment_rolling_code_counter(delta); }
// What sync() does before its first pass, and one pass of Secplus2::sync_helper(); 1 while
// something is still unknown
void dc_sp2_sync_start(FakeHost* h) { h->protocol_.sync_started(); }
int dc_sp2_sync_pass(FakeHost* h) { return h->protocol_.sync_pass(); }
// Paired devices cleared by PairedDevice, and learn turned on or off
void dc_sp2_clear_paired(FakeHost* h, int kind) { h->protocol_.clear_paired_devices(static_cast<esphome::ratgdo::PairedDevice>(kind)); }
void dc_sp2_learn(FakeHost* h, int on)
{
    if (on) {
        h->protocol_.activate_learn();
    } else {
        h->protocol_.inactivate_learn();
    }
}
// The replies a sync waits for, as Secplus2 reads them: the openings count, and a paired device
// count by PairedDevice
void dc_sp2_openings(FakeHost* h, int openings)
{
    using namespace esphome::ratgdo::secplus2;
    h->protocol_.arrive(Command(CommandType::OPENINGS, 0, static_cast<uint8_t>(openings >> 8), static_cast<uint8_t>(openings)));
}
void dc_sp2_paired(FakeHost* h, int kind, int count)
{
    using namespace esphome::ratgdo::secplus2;
    h->protocol_.arrive(Command(CommandType::PAIRED_DEVICES, static_cast<uint8_t>(kind), 0, static_cast<uint8_t>(count)));
}
// The counts stored from those replies: by PairedDevice, and 5 for the openings
int dc_sp2_counts(FakeHost* h, int which)
{
    const std::array counts { *h->paired_total, *h->paired_remotes, *h->paired_keypads, *h->paired_wall_controls,
        *h->paired_accessories };
    return which < 5 ? counts[which] : *h->openings;
}
// CommandQueue on its own. Each operation returns the DoorAction of the door command it removed,
// UNKNOWN for none
int dc_cq_add(FakeHost* h, int type, int nibble, int byte1, int byte2)
{
    return static_cast<int>(h->queue.add(sp2_command_(type, nibble, byte1, byte2)));
}
int dc_cq_cancel_door(FakeHost* h) { return static_cast<int>(h->queue.cancel_door()); }
int dc_cq_size() { return esphome::ratgdo::secplus2::CommandQueue::SIZE; }
void dc_cq_pop(FakeHost* h) { h->queue.pop_next(); }
static void cq_event_(const esphome::ratgdo::secplus2::Command& q)
{
    esphome::event("cq %s nibble=%u byte1=%u byte2=%u", esphome::ratgdo::secplus2::CommandType_to_string(q.type()), q.nibble(), q.byte1,
        q.byte2);
}
// One "cq" event per entry in sending order: the door command, then the others
void dc_cq_dump(FakeHost* h)
{
    if (h->queue.has_door()) {
        cq_event_(h->queue.door());
    }
    for (size_t i = 0; i < h->queue.size(); i++) {
        cq_event_(h->queue[i]);
    }
}
// A packet from the opener, by its CommandType value: it waits behind any before it
void dc_sp2_arrive(FakeHost* h, int type, int nibble, int byte1, int byte2) { h->protocol_.arrive(sp2_command_(type, nibble, byte1, byte2)); }
// What Secplus2::sync() does for the TTC state after its first pass
void dc_sp2_sync_ttc(FakeHost* h) { h->protocol_.sync_ttc(); }
// The hold switch turned on or off
void dc_sp2_ttc_hold(FakeHost* h, int hold) { h->protocol_.set_ttc_hold(hold != 0); }
void dc_sp2_ttc_set_limit_option(FakeHost* h, int index) { h->protocol_.set_ttc_limit_option(static_cast<size_t>(index)); }
// The select's options (ttc_limit_options.h): how many, and an option's seconds
int dc_ttc_limit_option_count() { return esphome::ratgdo::TTC_LIMIT_OPTION_COUNT; }
int dc_ttc_limit_option_seconds(int index) { return esphome::ratgdo::ttc_limit_option_seconds(static_cast<size_t>(index)); }
// Any other command, by its CommandType value, as the rest of Secplus2 sends them
void dc_sp2_command(FakeHost* h, int type, int nibble, int byte1, int byte2)
{
    h->protocol_.queue_command(sp2_command_(type, nibble, byte1, byte2));
}
#endif

#ifdef PROTOCOL_DRYCONTACT
// The limit switch inputs, as RATGDOComponent passes them on
void dc_dry_open_limit(FakeHost* h, int state)
{
    h->protocol_.open_switch = state != 0;
    h->protocol_.set_open_limit(state);
}
void dc_dry_close_limit(FakeHost* h, int state)
{
    h->protocol_.close_switch = state != 0;
    h->protocol_.set_close_limit(state);
}
void dc_dry_wall_button(FakeHost* h, int state)
{
    h->control_line_.set_level(state);
    h->protocol_.read_wall_button(esphome::millis());
}
// The optional discrete open and close outputs
void dc_dry_discrete_pins(FakeHost* h, int controls)
{
    h->protocol_.discrete_open_pin_ = &h->protocol_.open_pin;
    h->protocol_.discrete_close_pin_ = &h->protocol_.close_pin;
    h->protocol_.discrete_controls_ = controls != 0; // wired to the opener's Open and Close terminals
}
// Stop reverses while closing: a press while closing reverses the door
void dc_dry_stop_reverses_while_closing(FakeHost* h, int on)
{
#ifndef RATGDO_USE_ENCODER
    h->protocol_.stop_reverses_while_closing_ = on != 0;
#endif
}
// An obstruction check, as obstruction_loop() passes it on
int dc_dry_beam_break(FakeHost* h, uint32_t pulses, uint32_t elapsed_ms, int awake)
{
    return h->protocol_.beam_break(pulses, elapsed_ms, awake);
}
// The value of a constant the dry contact tests use, from the build (door.py DRY_CONSTANTS); -1 if
// unknown
int dc_dry_const(const char* name)
{
    using namespace esphome::ratgdo;
    struct Named {
        const char* name;
        int value;
    };
    static const Named NAMED[] = {
        { "PULSE_AVERAGE_CHECKS", FakeProtocol::PULSE_AVERAGE_CHECKS },
        { "OBSTRUCTION_PULSES_LOWER_LIMIT", static_cast<int>(OBSTRUCTION_PULSES_LOWER_LIMIT) },
        { "PRESS_MS", static_cast<int>(dry_contact::PRESS_MS) },
        { "PRESS_RELEASE_MS", static_cast<int>(dry_contact::PRESS_RELEASE_MS) },
        { "OBSTRUCTION_READ_MS", static_cast<int>(dry_contact::OBSTRUCTION_READ_MS) },
        { "HOLD_MS", FakeProtocol::HOLD_MS },
        { "REVERSAL_BREAK_MS", FakeProtocol::REVERSAL_BREAK_MS },
        { "WALL_BUTTON_DEBOUNCE_MS", static_cast<int>(dry_contact::WALL_BUTTON_DEBOUNCE_MS) },
    };
    for (const auto& n : NAMED) {
        if (std::strcmp(n.name, name) == 0) {
            return n.value;
        }
    }
    return -1;
}
#endif

#ifdef RATGDO_USE_ENCODER
static esphome::ratgdo::RATGDOEncoderSettings settings(int min, int max, int last, int min_cal, int max_cal)
{
    return { static_cast<int16_t>(min), static_cast<int16_t>(max), static_cast<int16_t>(last),
        static_cast<uint8_t>(min_cal), static_cast<uint8_t>(max_cal) };
}
// Calibration as setup_encoder_sensor() loads it from flash
void dc_load_calibration(FakeHost* h, int min, int max, int last, int min_cal, int max_cal)
{
    h->encoder_calibration_loaded(settings(min, max, last, min_cal, max_cal));
}
// The two calls a board makes at boot, and the preferences they use (stubs/esphome/core/preferences.h)
void de_set_encoder_sensor(FakeHost* h) { h->set_encoder_sensor(&h->sensor_); }
void de_setup_encoder_sensor(FakeHost* h) { h->setup_encoder_sensor(&h->sensor_); }
void pr_new_flash(int searches) { esphome::preferences_stub = { .searches = searches != 0 }; }
void pr_reboot() { esphome::preferences_stub.reboot(); }
void pr_setup_complete() { esphome::preferences_stub.setup_complete = true; }
int pr_loads() { return esphome::preferences_stub.loads; }
int pr_words_taken() { return static_cast<int>(esphome::preferences_stub.next); }
uint32_t pr_word(int at) { return esphome::preferences_stub.words[at]; }
// Another component's value: makes its preference and loads it, 0 for none
static esphome::ESPPreferenceObject g_other_value;
uint32_t pr_other_value()
{
    g_other_value = esphome::global_preferences->make_preference<uint32_t>(esphome::fnv1_hash_extend(esphome::FNV1_OFFSET_BASIS, "other"));
    uint32_t value = 0;
    g_other_value.load(&value);
    return value;
}
void pr_save_other_value(uint32_t value) { g_other_value.save(&value); }
void dc_set_reverse(FakeHost* h, int reverse) { h->encoder_.set_reversed(reverse); }
int dc_reverse(FakeHost* h) { return h->encoder_.reversed(); }
// What RATGDOComponent::loop() does with the counts the encoder interrupt collected
void dc_step(FakeHost* h, int delta) { h->on_encoder_update(h->encoder_.count() + delta); }
void dc_recalculate(FakeHost* h) { h->recalculate_encoder_state(); }
float de_sensor_shown(FakeHost* h) { return h->sensor_.shown; }
void dc_reset_calibration(FakeHost* h) { h->reset_encoder_calibration(); }
int dc_enc_min(FakeHost* h) { return h->encoder_.min_count(); }
int dc_enc_max(FakeHost* h) { return h->encoder_.max_count(); }
int dc_enc_last(FakeHost* h) { return h->encoder_.count(); }
int dc_enc_min_cal(FakeHost* h) { return h->encoder_.end_known(true); }
int dc_enc_max_cal(FakeHost* h) { return h->encoder_.end_known(false); }
// Whether the next stop is taken for one ratgdo sent, or for the end of a move to a position
int de_take_stop_sent(FakeHost* h) { return h->encoder_.take_stop_sent(); }
int de_take_position_stop(FakeHost* h) { return h->encoder_.take_position_stop(); }
void de_remove_sensor(FakeHost* h) { h->encoder_sensor_ = nullptr; }
int dc_manually_operated(FakeHost* h) { return static_cast<int>(*h->manually_operated_state); }

// An EncoderInput on its own with two pins, for test_encoder_input.py
struct EncoderPins {
    esphome::InternalGPIOPin a;
    esphome::InternalGPIOPin b;
    esphome::ratgdo::EncoderInput input;
    EncoderPins()
    {
        this->input.set_pin_a(&this->a);
        this->input.set_pin_b(&this->b);
    }
};
EncoderPins* ei_new() { return new EncoderPins(); }
void ei_free(EncoderPins* p) { delete p; }
void ei_setup(EncoderPins* p) { p->input.setup(); }
// The pin that changed interrupts. Where both do, the levels change before the one interrupt runs, as
// when it comes too late for one edge
void ei_pins(EncoderPins* p, int a, int b)
{
    esphome::InternalGPIOPin& changed = p->a.digital_read() != (a != 0) ? p->a : p->b;
    p->a.set_level(a);
    p->b.set_level(b);
    changed.interrupt();
}
int ei_take_steps(EncoderPins* p, uint32_t now)
{
    esphome::g_now = now;
    return p->input.take_steps();
}

// An EncoderTracker on its own, for test_encoder_tracker.py
using esphome::ratgdo::EncoderTracker;
EncoderTracker* et_new() { return new EncoderTracker(); }
void et_free(EncoderTracker* t) { delete t; }
void et_set_reverse(EncoderTracker* t, int reverse) { t->set_reversed(reverse); }
int et_step(EncoderTracker* t, int steps, uint32_t now) { return t->step(static_cast<int16_t>(steps), now); }
int et_end_move(EncoderTracker* t) { return t->end_move(); }
int et_moving(EncoderTracker* t) { return t->moving(); }
int et_moving_at(EncoderTracker* t, uint32_t now) { return t->moving_at(now); }
int et_steady(EncoderTracker* t) { return t->steady(); }
int et_opening(EncoderTracker* t) { return t->opening(); }
uint32_t et_stopped_wait_ms(EncoderTracker* t) { return t->stopped_wait_ms(); }
int et_count_to(EncoderTracker* t, int count) { return t->count_to(static_cast<int16_t>(count)); }
void et_learn_end(EncoderTracker* t, int lower) { t->learn_end(lower); }
int et_end_known(EncoderTracker* t, int lower) { return t->end_known(lower); }
int et_ends_known(EncoderTracker* t) { return t->ends_known(); }
int et_calibrated(EncoderTracker* t) { return t->calibrated(); }
int et_outside_ends(EncoderTracker* t) { return t->outside_ends(); }
int et_past_end(EncoderTracker* t, int decreasing) { return t->past_end(decreasing); }
int et_end_here(EncoderTracker* t) { return static_cast<int>(t->end_here()); }
float et_position(EncoderTracker* t) { return t->position(); }
float et_moving_position(EncoderTracker* t) { return t->moving_position(); }
void et_reset(EncoderTracker* t) { t->reset(); }
void et_forget_move(EncoderTracker* t) { t->forget_move(); }
void et_load(EncoderTracker* t, int min, int max, int last, int min_cal, int max_cal) { t->load(settings(min, max, last, min_cal, max_cal)); }
int et_moving_steadily_at(EncoderTracker* t, uint32_t now) { return t->moving_steadily_at(now); }
void et_rest_at(EncoderTracker* t, int count) { t->rest_at(static_cast<int16_t>(count)); }
int et_steps_from_rest(EncoderTracker* t) { return t->steps_from_rest(); }
void et_stop_sent(EncoderTracker* t, uint32_t now) { t->stop_sent(now); }
int et_take_stop_sent(EncoderTracker* t) { return t->take_stop_sent(); }
void et_position_stop_sent(EncoderTracker* t) { t->position_stop_sent(); }
void et_position_stop_called_off(EncoderTracker* t) { t->position_stop_called_off(); }
int et_take_position_stop(EncoderTracker* t) { return t->take_position_stop(); }
void et_set_first_update(EncoderTracker* t) { t->set_first_update(); }
int et_take_first_update(EncoderTracker* t) { return t->take_first_update(); }
#ifdef PROTOCOL_DRYCONTACT
void et_intend(EncoderTracker* t, int dir) { t->intend(static_cast<int8_t>(dir)); }
int et_intended(EncoderTracker* t) { return t->intended(); }
void et_intent_sent(EncoderTracker* t) { t->intent_sent(); }
void et_intent_called_off(EncoderTracker* t) { t->intent_called_off(); }
int et_last_opening(EncoderTracker* t) { return t->last_opening(); }
#else
int et_direction_new(EncoderTracker* t, uint32_t now) { return t->direction_new(now); }
void et_direction_reported(EncoderTracker* t) { t->direction_reported(); }
#endif
void et_settings(EncoderTracker* t, int* out)
{
    const auto s = t->settings();
    out[0] = s.min;
    out[1] = s.max;
    out[2] = s.last;
    out[3] = s.min_calibrated;
    out[4] = s.max_calibrated;
}
#endif
}
