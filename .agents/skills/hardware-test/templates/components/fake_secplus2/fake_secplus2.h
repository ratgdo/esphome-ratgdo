#pragma once
// Test-only fake Security+ 2.0 opener: hears ratgdo's wireline packets and answers as an opener does.
#include "esphome/core/component.h"
#include "esphome/core/preferences.h"
#include <cstdint>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <string>

namespace esphome::fake_secplus2 {

enum EvKind : uint8_t {
  EV_NONE,
  EV_STATUS,
  EV_MOTOR,
  EV_OPENINGS,
  EV_PAIRED,
  EV_ARRIVE,
  EV_PACKET,     // send cmd with nibble 1, byte1 a, byte2 b (TTC)
  EV_TTC_STATE,  // TTC_STATE with the state at send time
  EV_TTC_START,  // the door is about to report OPEN: start counting if auto close is on
};

enum class Sent : uint8_t {
  OK,
  BUSY,    // ratgdo holds the line: try again
  FAILED,  // encode or UART error, logged: the event is dropped
};

static constexpr uint32_t NO_QUERY = 0xffffffff;  // rolling codes have 28 bits

struct Ev {
  uint32_t due;
  EvKind kind;
  uint8_t a;
  uint8_t b;
  bool door;               // part of the door model's plan: cancelled by a new press, report() or play()
  uint32_t blocked_since;  // when a busy line first held this event back (0: not held)
  bool blocked_warned;
  uint16_t cmd;       // EV_PACKET
  uint8_t gen;        // the auto close count that sent it (0: not a count event); dropped once that count ends
  uint32_t reply_to;  // rolling code of the query this answers, or NO_QUERY
};

// Auto close (TTC) states the opener reports in TTC_STATE byte1
enum TtcState : uint8_t {
  TTC_COUNTING = 0x02,
  TTC_DISABLED = 0x09,
  TTC_HOLDING = 0x0a,
  TTC_CLOSING_ALERT = 0x0b,
  TTC_READY = 0x0c
};

struct SavedDoor {
  int32_t pos_ms;
  uint32_t door;
  int32_t last_dir;
};

class FakeSecplus2 : public Component {
 public:
  void set_pins(int tx, int rx) {
    this->tx_ = tx;
    this->rx_ = rx;
  }
  void set_client_id(uint32_t id) { this->client_id_ = id; }
  void setup() override;
  void loop() override;
  float get_setup_priority() const override { return setup_priority::HARDWARE; }

  // Door nibbles: 1 OPEN, 2 CLOSED, 3 STOPPED, 4 OPENING, 5 CLOSING
  void report(int door);    // cancel the plan, set the door and send STATUS now
  void set_door(int door);  // set the door silently: the next GET_STATUS answer
  void motor_on();
  void set_auto(bool on);  // react to DOOR_ACTION releases like an opener (default on)
  // Miss the next presses (0 to 100), each with its release: the opener acts on the release, so switching
  // auto off for the press alone still moves the door
  void ignore_presses(int presses);
  // Keep the line busy with noise bytes, with no gap that ratgdo could send in (1 to 60000 ms, within the case)
  void noise(int ms);
  // each setter logs an error and keeps the old value when the new one is out of range
  void set_early_stop_reply(int door);  // 2 CLOSED or 3 STOPPED
  void set_travel_ms(int ms);           // the three timing setters: 0 to 600000 ms
  void set_react_ms(int ms);
  void set_status_reply_ms(int ms);
  // "1200:4,2100:M,3600:3": ms from now, then a door nibble or M (MOTOR_ON). Cancels the plan first
  void play(const std::string &spec);
  void cancel_plan();
  // the case boundary: what was asked for and is not done by now never will be
  void end_case();
  // ratgdo is about to be reset: drop the replies to its queries. The door and auto close go on
  void ratgdo_reset();

  // Auto close (TTC), as a real opener runs it (recipes.md, "Auto close (TTC) and wall controls")
  void set_ttc_limit(int seconds);            // 0 turns auto close off, as TTC_SET_LIMIT does
  void set_ttc_limit_from_wall(int seconds);  // the same, then reports the state
  void set_ttc_hold(bool hold);
  // Leave out the TTC_STATE Counting after the countdown starts (a lost report)
  void set_ttc_skip_counting_report(bool skip) { this->ttc_skip_counting_report_ = skip; }
  void drop_next_ttc_limit_reply() { this->ttc_drop_limit_reply_ = true; }
  // The state the next TTC_GET_STATE from ratgdo is answered with, once (0: the real state)
  void set_ttc_readback_state(int state);
  // 0: the countdown's check counts as answered when a wall control answers it; 1 always; 2 never
  void set_ttc_answer_mode(int mode);

 protected:
  void read_();
  void handle_(uint32_t rolling, uint64_t fixed, uint32_t data);
  void door_action_(uint8_t action);
  void end_ignore_();
  void noise_fill_();
  void noise_loop_();
  void start_move_(bool opening);
  void turn_at_top_();
  Ev *schedule_(uint32_t delay, EvKind kind, uint8_t a, uint8_t b, bool door);  // nullptr: queue full
  bool plan_ok_(bool queued, const char *what);
  bool fire_(Ev &ev);
  bool schedule_packet_(uint32_t delay, uint16_t cmd, uint8_t byte1, uint8_t byte2);
  bool ttc_count_ev_(uint32_t delay, EvKind kind, uint16_t cmd, uint8_t a, uint8_t b);  // tagged with ttc_gen_
  void ttc_end_count_();                // phase 0, and the count's queued events go stale
  bool ttc_set_reported_(int seconds);  // set the limit, then report TTC_LIMIT and the state
  void handle_ttc_(uint32_t id, uint16_t cmd, uint8_t byte1, uint8_t byte2);
  bool ttc_on_() const { return this->ttc_limit_ != 0 && !this->ttc_disabled_; }
  uint8_t ttc_state_() const;
  void ttc_start_(uint32_t delay);
  void ttc_stop_(uint8_t report, uint32_t delay);
  void ttc_loop_(uint32_t now);
  bool ttc_answered_() const;
  bool ttc_limit_reply_();
  Sent send_(uint16_t cmd, uint8_t nibble, uint8_t byte1, uint8_t byte2);
  Sent send_status_(uint8_t door);
  bool line_busy_();
  int32_t pos_now_();
  void apply_door_(uint8_t door);
  void save_door_();

  int tx_{22};
  int rx_{21};
  uint32_t client_id_{0x00A5A5A5};
  uint32_t rolling_{0x2000};
  // the door
  uint8_t door_{2};
  ESPPreferenceObject door_pref_;  // the last door at rest, so a reset does not close it
  uint8_t light_{1};
  uint8_t lock_{0};
  uint16_t openings_{900};
  int8_t moving_{0};  // +1 opening, -1 closing
  int8_t last_dir_{-1};
  bool pending_start_{false};
  bool pending_close_{false};  // that start is a CLOSE
  int32_t pos_ms_{0};          // 0 closed .. travel_ms_ open, at move_t0_
  uint32_t move_t0_{0};
  // behaviour
  bool auto_{true};
  int early_stop_reply_{3};
  int travel_ms_{12000};
  int react_ms_{1000};
  int status_reply_ms_{150};
  // receiver
  uint8_t rx_buf_[19];
  int rx_n_{0};
  uint32_t rx_sync_{0};
  uint32_t rx_pulse_us_{0};  // the preamble before the packet in rx_buf_ (0: not known)
  uint32_t rx_last_ms_{0};
  uint32_t rx_skip_{0};  // bytes read while hunting for a header
  QueueHandle_t rx_events_{nullptr};
  bool line_was_busy_{false};  // the last send_() found the line busy
  // the DOOR_ACTION press waiting for its release
  bool held_{false};
  uint8_t held_action_{0};
  uint32_t held_rolling_{0};
  uint32_t held_id_{0};
  uint32_t held_ms_{0};
  bool held_ignored_{false};  // that press is one to miss, its release too
  int ignore_{0};
  uint32_t noise_ms_{0};  // 0: no noise
  uint32_t noise_start_{0};
  size_t noise_at_{0};
  uint32_t noise_gaps_{0};
  Ev evs_[32]{};
  uint32_t answering_{NO_QUERY};    // the query handle_() is on: schedule_() tags its replies
  uint32_t replying_to_{NO_QUERY};  // the query the event in fire_() answers, for the TX line
  // auto close (TTC)
  uint16_t ttc_limit_{0};
  bool ttc_disabled_{false};
  bool ttc_hold_{false};
  uint8_t ttc_phase_{0};         // 0 idle, 1 counting, 2 closing alert
  uint8_t ttc_gen_{1};           // the current count's generation, never 0
  uint32_t ttc_zero_ms_{0};      // when the count reaches zero
  uint32_t ttc_counting_ms_{0};  // when the count's Counting report is due
  uint32_t ttc_next_ms_{0};      // the next countdown broadcast
  uint16_t ttc_next_value_{0};
  uint32_t ttc_alert_end_ms_{0};
  bool ttc_wall_answered_{false};  // a wall control answered this count's check
  bool ttc_near_check_{false};     // the check before zero went out
  bool ttc_skip_counting_report_{false};
  bool ttc_drop_limit_reply_{false};
  uint8_t ttc_readback_state_{0};
  uint8_t ttc_answer_mode_{0};
};

}  // namespace esphome::fake_secplus2
