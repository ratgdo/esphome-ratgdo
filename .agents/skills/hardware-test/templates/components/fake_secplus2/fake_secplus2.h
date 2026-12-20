#pragma once
// Test-only fake Security+ 2.0 opener: hears ratgdo's wireline packets and answers as an opener does.
#include "esphome/core/component.h"
#include <cstdint>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <string>

namespace esphome::fake_secplus2 {

enum EvKind : uint8_t { EV_NONE,
    EV_STATUS,
    EV_MOTOR,
    EV_OPENINGS,
    EV_PAIRED,
    EV_ARRIVE };

enum class Sent : uint8_t { OK,
    BUSY, // ratgdo holds the line: try again
    FAILED }; // encode or UART error, logged: the event is dropped

struct Ev {
    uint32_t due;
    EvKind kind;
    uint8_t a;
    uint8_t b;
    bool door; // part of the door model's plan: cancelled by a new press, report() or play()
    uint32_t blocked_since; // when a busy line first held this event back (0: not held)
    bool blocked_warned;
};

class FakeSecplus2 : public Component {
public:
    void set_pins(int tx, int rx)
    {
        this->tx_ = tx;
        this->rx_ = rx;
    }
    void set_client_id(uint32_t id) { this->client_id_ = id; }
    void setup() override;
    void loop() override;
    float get_setup_priority() const override { return setup_priority::HARDWARE; }

    // Door nibbles: 1 OPEN, 2 CLOSED, 3 STOPPED, 4 OPENING, 5 CLOSING
    void report(int door); // cancel the plan, set the door and send STATUS now
    void set_door(int door); // set the door silently: the next GET_STATUS answer
    void motor_on();
    void set_auto(bool on); // react to DOOR_ACTION releases like an opener (default on)
    // each setter logs an error and keeps the old value when the new one is out of range
    void set_early_stop_reply(int door); // 2 CLOSED or 3 STOPPED
    void set_travel_ms(int ms); // the three timing setters: 0 to 600000 ms
    void set_react_ms(int ms);
    void set_status_reply_ms(int ms);
    // "1200:4,2100:M,3600:3": ms from now, then a door nibble or M (MOTOR_ON). Cancels the plan first
    void play(const std::string& spec);
    void cancel_plan();
    // the case boundary: a press still held is never released
    void end_case();

protected:
    void read_();
    void handle_(uint32_t rolling, uint64_t fixed, uint32_t data);
    void door_action_(uint8_t action);
    void start_move_(bool opening);
    bool schedule_(uint32_t delay, EvKind kind, uint8_t a, uint8_t b, bool door);
    bool plan_ok_(bool queued, const char* what);
    bool fire_(Ev& ev);
    Sent send_(uint16_t cmd, uint8_t nibble, uint8_t byte1, uint8_t byte2);
    Sent send_status_(uint8_t door);
    bool line_busy_();
    int32_t pos_now_();
    void apply_door_(uint8_t door);

    int tx_ { 22 };
    int rx_ { 21 };
    uint32_t client_id_ { 0x00A5A5A5 };
    uint32_t rolling_ { 0x2000 };
    // the door
    uint8_t door_ { 2 };
    uint8_t light_ { 1 };
    uint8_t lock_ { 0 };
    uint16_t openings_ { 900 };
    int8_t moving_ { 0 }; // +1 opening, -1 closing
    int8_t last_dir_ { -1 };
    bool pending_start_ { false };
    int32_t pos_ms_ { 0 }; // 0 closed .. travel_ms_ open, at move_t0_
    uint32_t move_t0_ { 0 };
    // behaviour
    bool auto_ { true };
    int early_stop_reply_ { 3 };
    int travel_ms_ { 12000 };
    int react_ms_ { 1000 };
    int status_reply_ms_ { 150 };
    // receiver
    uint8_t rx_buf_[19];
    int rx_n_ { 0 };
    uint32_t rx_sync_ { 0 };
    uint32_t rx_last_ms_ { 0 };
    uint32_t rx_skip_ { 0 }; // bytes read while hunting for a header
    QueueHandle_t rx_events_ { nullptr };
    bool line_was_busy_ { false }; // the last send_() found the line busy
    // the DOOR_ACTION press waiting for its release
    bool held_ { false };
    uint8_t held_action_ { 0 };
    uint32_t held_rolling_ { 0 };
    uint32_t held_id_ { 0 };
    uint32_t held_ms_ { 0 };
    Ev evs_[32] { };
};

} // namespace esphome::fake_secplus2
