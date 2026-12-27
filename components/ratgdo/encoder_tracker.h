#pragma once

#include <algorithm>
#include <cstdint>
#include <cstdlib>

#include "esphome/core/helpers.h"
#include "ratgdo_state.h"

namespace esphome::ratgdo {

// Calibration data persisted in NVS.
// int16_t is sufficient: typical travel is 12-18 pulses so even with decades
// of floating-bound drift the values stay well within ±32767.
struct __attribute__((packed)) RATGDOEncoderSettings {
  // min_calibrated: bit 0 the end, bits 1 and 2 the direction Security+ learned (dry contact
  // boards restore theirs from the Encoder Reverse switch). A calibration saved before had 0 or 1
  // there: the direction unknown
  static constexpr uint8_t CALIBRATED = 1 << 0;
  static constexpr uint8_t DIRECTION_KNOWN = 1 << 1;
  static constexpr uint8_t REVERSE = 1 << 2;

  int16_t min;
  int16_t max;
  int16_t last;
  uint8_t min_calibrated;
  uint8_t max_calibrated;
};
static_assert(sizeof(RATGDOEncoderSettings) == 8, "the saved calibration keeps its layout");

// What ratgdo knows about the encoder: where the count is, the ends learned, which way it moves and
// when it last stepped, and what the commands sent mean for the next stop. Held by value in
// HubEncoder (hub_encoder.h), which keeps the sensor and the saved settings; the pins are
// EncoderInput's (encoder_input.h). The members go from large to small, so no padding lies between them, and the bits
// share two bytes
class EncoderTracker {
 public:
  // The door is declared stopped when no step arrives for twice the largest gap between steps of
  // this move, but at least STOPPED_WAIT_MIN_MS and at most STOPPED_WAIT_MAX_MS. Before the move has
  // a gap of its own, the last real move's (one with MIN_MOVE_GAPS gaps, not a wobble) times it, or
  // the maximum until one is known after boot, so a slow door (one step every 2 s or more) is not
  // declared stopped between steps.
  static constexpr uint32_t STOPPED_WAIT_MIN_MS = 2000;
  static constexpr uint32_t STOPPED_WAIT_MAX_MS = 10000;
  static constexpr uint8_t MIN_MOVE_GAPS = 3;
  // No step for this long at the end the door moves to: it has arrived (arrived_at())
  static constexpr uint32_t ARRIVED_MS = 500;
  // Consecutive steps the other way that confirm a reversal mid-travel, not an oscillation
  static constexpr int8_t REVERSAL_STEPS = 3;

  // The count now is count. Returns the steps since the last one, for step() if not 0
  int16_t count_to(int16_t count) {
    const int16_t steps = static_cast<int16_t>(count - this->last_);
    this->last_ = count;
    return steps;
  }

  // The count changed by steps (not 0) at now. Returns whether this began a move
  bool step(int16_t steps, uint32_t now) {
    const int8_t dir = (steps > 0) ? 1 : -1;
    const bool begins = !this->moving();

    // The largest gap between steps that carry on in the same direction within this move times the
    // wait for its stop. A first step, or one after a turn, is not a gap: the door may have paused
    if (!begins && dir == this->last_dir_) {
      const uint32_t gap = now - this->last_step_ms_;
      if (gap <= STOPPED_WAIT_MAX_MS) {
        this->move_gap_ms_ = std::max<uint16_t>(this->move_gap_ms_, gap);
        if (this->move_gaps_ < MIN_MOVE_GAPS) {
          this->move_gaps_++;
        }
      }
    }
    this->last_step_ms_ = now;
    this->last_dir_ = dir;

    // The first step of a move gives its direction. After that only REVERSAL_STEPS consecutive
    // steps the other way change it, which filters oscillations
    if (dir == this->travel_dir_) {
      this->reverse_count_ = 0;
    } else if (begins || ++this->reverse_count_ >= REVERSAL_STEPS) {
      this->travel_dir_ = dir;
      this->reverse_count_ = 0;
#ifdef PROTOCOL_DRYCONTACT
      // Turned after a pulse that was to stop it, as some openers do when closing: missed now, not after its coast
      if (!begins && this->stop_commanded_ms_ != 0) {
        this->stop_commanded_ms_ = now - STOPPED_WAIT_MAX_MS - 1;
      }
#endif
#if defined(PROTOCOL_SECPLUSV1) || defined(PROTOCOL_SECPLUSV2)
      this->dir_new_ = true;
#endif
    }
    return begins;
  }

  // The door stopped, so the next step begins a move. Returns whether this was a real move, whose
  // largest gap then times the next one's first step, and not a wobble of a few steps. stopped: ratgdo
  // stopped it, so it was no wobble however short
  bool end_move([[maybe_unused]] bool stopped = false) {
    const bool real = this->move_gaps_ >= MIN_MOVE_GAPS;
    if (real) {
      this->last_move_gap_ms_ = this->move_gap_ms_;
    }
#ifdef PROTOCOL_DRYCONTACT
    // Not known after steps against the move, a turn not confirmed yet, nor after a few steps against
    // the last move, which may be the door settling
    const bool known = this->steady() && (real || stopped || this->travel_dir_ == this->rest_dir_);
    this->rest_dir_ = known ? this->travel_dir_ : 0;
    this->sent_dir_ = 0;  // its press is answered
#endif
    this->move_gap_ms_ = 0;
    this->forget_move();
    return real;
  }

  // A move is under way: a step came, and no end_move() since
  bool moving() const { return this->travel_dir_ != 0; }
  // The same, with a step in the last STOPPED_WAIT_MIN_MS
  bool moving_at(uint32_t now) const { return this->moving() && now - this->last_step_ms_ < STOPPED_WAIT_MIN_MS; }
  // The latest step goes the way of the move, which can be one before a turn not confirmed yet
  bool steady() const { return this->moving() && this->last_dir_ == this->travel_dir_; }
  // Whether the door opens as the count goes this way (its sign; not 0)
  bool opens(int dir) const { return (dir > 0) != this->reverse_; }
  // The way of the move, as the door goes; only while moving()
  bool opening() const { return this->opens(this->travel_dir_); }

  // How long to wait for the next step before the door is taken as stopped. Openers slow down near
  // the limit to arrive quietly (soft stop), so the gaps grow at the end of every move: the largest
  // one sets the wait, never a fixed time or the first gap. This move's gaps once it has one, so a
  // fast move after a slow one is not held
  uint32_t stopped_wait_ms() const {
    const uint32_t gap = this->move_gap_ms_ != 0 ? this->move_gap_ms_ : this->last_move_gap_ms_;
    if (gap == 0) {
      return STOPPED_WAIT_MAX_MS;
    }
    return clamp(2 * gap, STOPPED_WAIT_MIN_MS, STOPPED_WAIT_MAX_MS);
  }

  // Once calibrated: the door is at the end it moves to, or bounced back from it by a step, with no
  // step for ARRIVED_MS. Sooner than its stopped wait, which a soft stop makes several seconds long. A
  // step short of the end it may still move: that step is part of the travel, and the slowest. Past the
  // end the learned one does not fit, and nothing tells where the door stops
  inline bool ESPHOME_ALWAYS_INLINE arrived_at(uint32_t now) const {
    const int to_end = this->travel_dir_ > 0 ? this->max_ - this->last_ : this->last_ - this->min_;
    return this->moving() && now - this->last_step_ms_ >= ARRIVED_MS && to_end >= 0 &&
           to_end <= (this->steady() ? 0 : 1);
  }

  // Two steps or more the same way with a step in the last STOPPED_WAIT_MIN_MS: no one-step wobble
  inline bool ESPHOME_ALWAYS_INLINE moving_steadily_at(uint32_t now) const {
    return this->moving_at(now) && this->move_gaps_ != 0 && this->steady();
  }

  // A stop at each end was learned. & rather than &&: one test of both bits
  bool ends_known() const { return this->min_cal_ & this->max_cal_; }
  // Both ends are known and apart, so the count gives a position
  bool calibrated() const { return this->ends_known() && this->max_ != this->min_; }
  // The count is past an end learned: a saved one no longer fits
  bool outside_ends() const {
    return (this->min_cal_ && this->last_ < this->min_) || (this->max_cal_ && this->last_ > this->max_);
  }
  // The count went past the end it was moving towards, the lower one if decreasing
  bool past_end(bool decreasing) const { return decreasing ? this->last_ < this->min_ : this->last_ > this->max_; }

  inline int16_t ESPHOME_ALWAYS_INLINE closed_count() const { return this->reverse_ ? this->max_ : this->min_; }
  inline int16_t ESPHOME_ALWAYS_INLINE open_count() const { return this->reverse_ ? this->min_ : this->max_; }
  inline int16_t ESPHOME_ALWAYS_INLINE steps_to_closed() const {
    return static_cast<int16_t>(std::abs(this->last_ - this->closed_count()));
  }
  inline int16_t ESPHOME_ALWAYS_INLINE steps_to_open() const {
    return static_cast<int16_t>(std::abs(this->last_ - this->open_count()));
  }

  // Once calibrated: the end the count is at, within a step, or STOPPED between them
  inline DoorState ESPHOME_ALWAYS_INLINE end_here() const {
    const int16_t to_closed = this->steps_to_closed();
    const int16_t to_open = this->steps_to_open();
    if (to_closed <= 1 && to_closed <= to_open) {
      return DoorState::CLOSED;
    }
    return to_open <= 1 ? DoorState::OPEN : DoorState::STOPPED;
  }

  // Once calibrated: where the count puts the door, 0 closed to 1 open
  inline float ESPHOME_ALWAYS_INLINE position() const { return this->position_at_(this->fraction_()); }

  // The same while the door moves: within a step of an end it is at the end
  float moving_position() const {
    const int16_t to_min = static_cast<int16_t>(std::abs(this->last_ - this->min_));
    const int16_t to_max = static_cast<int16_t>(std::abs(this->last_ - this->max_));
    const bool at_min = to_min <= 1 && to_min <= to_max;
    return this->position_at_(at_min ? 0.0f : to_max <= 1 ? 1.0f : this->fraction_());
  }

  // Whether a stop at the lower end, or the upper one, was learned
  bool end_known(bool lower) const { return lower ? this->min_cal_ : this->max_cal_; }
  // The door stopped by itself at the lower end, or the upper one: the count here is that end
  void learn_end(bool lower) {
    if (lower) {
      this->min_ = this->last_;
      this->min_cal_ = true;
    } else {
      this->max_ = this->last_;
      this->max_cal_ = true;
    }
  }

  // Forget the ends and count from 0 here. The direction learned stays: it is not part of the
  // calibration. A move under way keeps its direction too, unless forget_move() follows
  void reset() {
    // Where the door sat before the steps not yet shown as motion, and where a move was reported, on the
    // new count
    this->rest_count_ -= this->last_;
#if defined(PROTOCOL_SECPLUSV1) || defined(PROTOCOL_SECPLUSV2)
    this->report_count_ -= this->last_;
#endif
    this->min_ = this->max_ = this->last_ = 0;
    this->min_cal_ = this->max_cal_ = false;
  }
  // No move is under way: the steps taken were none, or it is over
  void forget_move() {
    this->travel_dir_ = 0;
    this->move_gaps_ = 0;
  }

  RATGDOEncoderSettings settings() const {
    RATGDOEncoderSettings s;
    s.min = this->min_;
    s.max = this->max_;
    s.last = this->last_;
    s.min_calibrated = this->min_cal_;
#if defined(PROTOCOL_SECPLUSV1) || defined(PROTOCOL_SECPLUSV2)
    if (this->dir_known_) {
      s.min_calibrated |=
          RATGDOEncoderSettings::DIRECTION_KNOWN | (this->reverse_ ? RATGDOEncoderSettings::REVERSE : 0);
    }
#endif
    s.max_calibrated = this->max_cal_;
    return s;
  }
  inline void ESPHOME_ALWAYS_INLINE load(const RATGDOEncoderSettings &saved) {
    this->min_ = saved.min;
    this->max_ = saved.max;
    this->last_ = saved.last;
    this->min_cal_ = (saved.min_calibrated & RATGDOEncoderSettings::CALIBRATED) != 0;
    this->max_cal_ = (saved.max_calibrated & RATGDOEncoderSettings::CALIBRATED) != 0;
#if defined(PROTOCOL_SECPLUSV1) || defined(PROTOCOL_SECPLUSV2)
    this->dir_known_ = (saved.min_calibrated & RATGDOEncoderSettings::DIRECTION_KNOWN) != 0;
    this->reverse_ = (saved.min_calibrated & RATGDOEncoderSettings::REVERSE) != 0;
#endif
  }

  int16_t count() const { return this->last_; }
  int16_t min_count() const { return this->min_; }
  int16_t max_count() const { return this->max_; }
  uint32_t last_step_ms() const { return this->last_step_ms_; }
  // The way the count goes in this move: +1 up, -1 down, 0 for no move
  int8_t direction() const { return this->travel_dir_; }
  // The count goes down as the door opens
  bool reversed() const { return this->reverse_; }
  void set_reversed(bool reversed) { this->reverse_ = reversed; }

  // The saved count waits for its one check at boot: true the first time
  bool take_first_update() {
    const bool first = this->first_update_;
    this->first_update_ = false;
    return first;
  }

  // Where the door sat before a step that may begin a move
  void rest_at(int16_t count) { this->rest_count_ = count; }
  int steps_from_rest() const { return std::abs(this->last_ - this->rest_count_); }

  // ratgdo sent a pulse that can stop the door mid-travel
  void stop_sent(uint32_t now) { this->stop_commanded_ms_ = std::max<uint32_t>(now, 1); }
  // The door still steps after that pulse for longer than it could coast, the stopped wait, so the pulse did not
  // stop it: it may have started it
  bool stop_missed() const { return this->moving() && this->stop_commanded_ms_ != 0 && this->past_coast_(); }
  // The door stopped, before end_move(): whether by the pulse stop_sent() noted, which is then done
  // with. Not if it kept going past its coast, the stopped wait (the wall button restarted it, or it
  // reversed), and stopped by itself later
  bool take_stop_sent() {
    const bool stopped = this->stop_commanded_ms_ != 0 && !this->stop_missed();
    this->stop_commanded_ms_ = 0;
    return stopped;
  }

  // The stop at the end of a move to a position is on its way: where the door stops is no end
  void position_stop_sent() { this->position_stop_pending_ = true; }
  void position_stop_called_off() { this->position_stop_pending_ = false; }
  bool take_position_stop() {
    const bool pending = this->position_stop_pending_;
    this->position_stop_pending_ = false;
    return pending;
  }

#ifdef PROTOCOL_DRYCONTACT
  // The way a command means the door to go: +1 open, -1 close, 0 none
  void intend(int8_t dir) { this->intended_dir_ = dir; }
  int8_t intended() const { return this->intended_dir_; }
  // A press went out with that intent. One called off later, unsent, goes back to it
  void intent_sent() { this->sent_dir_ = this->intended_dir_; }
  void way_sent(int8_t dir) { this->sent_dir_ = dir; }
  void intent_called_off() { this->intended_dir_ = this->sent_dir_; }
  // A press went out that starts the door, and no step has shown the move yet: until the state changes, another
  // press goes out, or the time for it is over (DryContactEncoder::press_going_out())
  void press_starts() {
    this->starting_ = true;
    // The door may never have moved after an earlier pulse: that one is not missed when this move's steps come
    this->stop_commanded_ms_ = 0;
  }
  void __attribute__((noinline)) clear_starting() { this->starting_ = false; }  // inlined, each use takes more flash
  bool starting() const { return this->starting_; }
  // The way the last press asked: 0 for a Toggle, or for one that stops the door
  int8_t sent() const { return this->sent_dir_; }
  // The way the door goes, or went last when it is at rest
  bool last_opening() const { return this->opens(this->moving() ? this->travel_dir_ : this->last_dir_); }
  // An Open or a Close went out and the count has changed since, which way ever: once is enough
  bool started_by_press() const { return this->sent_dir_ != 0 && this->moving(); }
  // At rest, whether the door is known to have come here going down (end_move()); not after a restart,
  // nor once it has started to move again
  bool ESPHOME_ALWAYS_INLINE came_down() const {
    return !this->moving() && this->rest_dir_ == (this->reverse_ ? 1 : -1);
  }
#endif

#if defined(PROTOCOL_SECPLUSV1) || defined(PROTOCOL_SECPLUSV2)
  // At now, the encoder shows which way this move goes, for the opener's report to compare with
  bool direction_new(uint32_t now) const {
    return this->dir_new_ && this->steady() && now - this->last_step_ms_ <= STOPPED_WAIT_MIN_MS;
  }
  void direction_reported() { this->dir_new_ = false; }
  // The opener reports a move, and the steps the count has gone since, up or down
  void move_reported() { this->report_count_ = this->last_; }
  int steps_since_report() const { return this->last_ - this->report_count_; }
  bool direction_known() const { return this->dir_known_; }
  void set_direction_known() { this->dir_known_ = true; }
#endif

 private:
  // The last step came later than the door could coast after ratgdo's last pulse, the stopped wait. Signed: the
  // stop usually comes after the door's last step
  bool past_coast_() const {
    return static_cast<int32_t>(this->last_step_ms_ - this->stop_commanded_ms_ - this->stopped_wait_ms()) > 0;
  }
  // The count from the lower end (0) to the upper one (1)
  inline float ESPHOME_ALWAYS_INLINE fraction_() const {
    return static_cast<float>(this->last_ - this->min_) / static_cast<float>(this->max_ - this->min_);
  }
  float position_at_(float fraction) const { return clamp(this->reverse_ ? 1.0f - fraction : fraction, 0.0f, 1.0f); }

  uint32_t last_step_ms_{0};
  uint32_t stop_commanded_ms_{0};  // when ratgdo sent a pulse that can stop the door mid-travel; 0 if none
  int16_t min_{0};                 // the ends: the lowest and the highest count, whatever reverse_ says
  int16_t max_{0};
  int16_t last_{0};        // the count now
  int16_t rest_count_{0};  // the count where the door sat when the motion wait was armed
#if defined(PROTOCOL_SECPLUSV1) || defined(PROTOCOL_SECPLUSV2)
  int16_t report_count_{0};  // the count when the opener last reported a move
#endif
  uint16_t move_gap_ms_{0};       // largest gap between steps of the current move
  uint16_t last_move_gap_ms_{0};  // largest gap of the last real move (MIN_MOVE_GAPS)
  // direction of the current move, 0 at rest; latched from first tick; immune to end-of-travel oscillation
  int8_t travel_dir_{0};
#ifdef PROTOCOL_DRYCONTACT
  int8_t intended_dir_{0};  // intended motion: +1=open, -1=close, 0=none
#endif
  bool reverse_ : 1 {false};  // the count goes down as the door opens
  bool min_cal_ : 1 {false};
  bool max_cal_ : 1 {false};
  bool first_update_ : 1 {true};  // the saved count is not checked yet
  bool position_stop_pending_ : 1 {false};
#if defined(PROTOCOL_SECPLUSV1) || defined(PROTOCOL_SECPLUSV2)
  bool dir_known_ : 1 {false};  // reverse_ learned from a move, now or before the boot
  bool dir_new_ : 1 {false};    // travel_dir_ was latched since the opener's last report
#endif
#ifdef PROTOCOL_DRYCONTACT
  bool starting_ : 1 {false};  // press_starts(). Here it fills the bit left before the two-bit fields
#endif
  // After the flags: before them, each use took more flash
  int8_t last_dir_ : 2 {0};        // sign of last delta: +1 increasing, -1 decreasing
  uint8_t move_gaps_ : 2 {0};      // gaps measured in the current move, up to MIN_MOVE_GAPS
  uint8_t reverse_count_ : 2 {0};  // consecutive steps opposite to travel_dir_; used to confirm real reversals
#ifdef PROTOCOL_DRYCONTACT
  // intended_dir_ as the last press went out: a waiting press called off leaves it so
  int8_t sent_dir_ : 2 {0};
  int8_t rest_dir_ : 2 {0};  // the way of the last move, 0 when not known (came_down())
#endif
};
static_assert(EncoderTracker::MIN_MOVE_GAPS <= 3 && EncoderTracker::REVERSAL_STEPS <= 3,
              "move_gaps_ and reverse_count_ have 2 bits");
static_assert(sizeof(EncoderTracker) <= 28, "EncoderTracker grew: every encoder board pays for it in RAM");

}  // namespace esphome::ratgdo
