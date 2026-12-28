#include "fake_secplus2.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include <algorithm>
#include <cstdlib>
#include <driver/gpio.h>
#include <driver/uart.h>
#include <esp_rom_gpio.h>
#include <esp_timer.h>
#include <rom/ets_sys.h>
#include <soc/gpio_sig_map.h>

extern "C" {
#include "secplus.h"
}

namespace esphome::fake_secplus2 {

static const char *const TAG = "fake_secplus2";
static constexpr uart_port_t PORT = UART_NUM_1;
// ratgdo's 1.3 ms preamble break reads as a 0x00 or two before each header
static constexpr uint32_t RX_PREAMBLE_BYTES = 2;
// ratgdo sends a press's release 150 ms later, or once a busy line frees; it drops its queue after 10 s busy
static constexpr uint32_t RELEASE_WAIT_MS = 10500;
// An Open right after a Close, on a real opener: OPENING comes this much later than after a normal Open. A door that
// had not left the top yet reports STOPPED this long after that
static constexpr uint32_t TURN_MS = 800;
static constexpr uint32_t TOP_STOP_MS = 1700;
static const char *const DOORS[] = {"UNKNOWN", "OPEN", "CLOSED", "STOPPED", "OPENING", "CLOSING", "?6", "?7"};
static const char *const ACTIONS[] = {"CLOSE", "OPEN", "TOGGLE", "STOP"};

// Queries: a reply to one is dropped when ratgdo is reset, and its TX line names the query
static bool is_query(uint16_t cmd) {
  return cmd == 0x080 || cmd == 0x48b || cmd == 0x307 || cmd == 0x0a0 || cmd == 0x400 || cmd == 0x409;
}

static const char *door_name(uint8_t d) { return DOORS[d & 7]; }
// STATUS byte1 bit 6: the beam is clear (ratgdo reads 0 as OBSTRUCTED until it finds the pulse sensor)
static constexpr uint8_t STATUS_BEAM_CLEAR = 0x40;
// Auto close (TTC) timing, from captures of a real opener: its countdown "minute" runs slow, the
// countdown starts about 1 s before it reports OPEN, its own check follows the countdown and Counting
// the check, and the closing alert lasts about 8.3 s before Ready and the close
static constexpr uint32_t TTC_MINUTE_MS = 63500;
static constexpr uint32_t TTC_START_BEFORE_OPEN_MS = 1040;
static constexpr uint32_t TTC_CHECK_MS = 80;          // countdown to its check
static constexpr uint32_t TTC_COUNTING_MS = 155;      // countdown to Counting
static constexpr uint32_t TTC_NEAR_CHECK_MS = 10600;  // the second check, before zero, if unanswered
static constexpr uint32_t TTC_ALERT_MS = 8300;
static constexpr uint32_t TTC_REPLY_MS = 160;          // a TTC query or set answered
static constexpr uint8_t TTC_WALL_CONTROL_ACK = 0x01;  // TTC_STATE byte1 of a wall control's answer

// The last pulse over 1 ms on the RX pad: ratgdo's preamble (a data byte is high for 0.94 ms at most). read_()
// takes it at the packet's header, or drops it when none follows. Two before one header can belong to either
// packet: 0
static portMUX_TYPE pulse_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t pulse_us = 0, pulse_end_ms = 0;
static bool pulse_taken = true;
static void IRAM_ATTR pulse_isr(void *pin) {
  static int64_t high_since = 0;
  const int64_t now = esp_timer_get_time();
  if (gpio_get_level((gpio_num_t) (intptr_t) pin)) {
    high_since = now;
    return;
  }
  // 0: this fall's rise was missed, so its length is not known
  const int64_t high = high_since != 0 ? now - high_since : 0;
  high_since = 0;
  if (high <= 1000)
    return;
  portENTER_CRITICAL_ISR(&pulse_mux);
  pulse_us = pulse_taken ? high : 0;
  pulse_end_ms = now / 1000;
  pulse_taken = false;
  portEXIT_CRITICAL_ISR(&pulse_mux);
}

// The pulse not taken yet; with orphan_ms, only drops one that ended longer ago than that
static uint32_t take_pulse(uint32_t orphan_ms = 0) {
  portENTER_CRITICAL(&pulse_mux);
  const uint32_t length = pulse_us;
  if (orphan_ms == 0 || (uint32_t) (esp_timer_get_time() / 1000) - pulse_end_ms > orphan_ms) {
    pulse_us = 0;
    pulse_taken = true;
  }
  portEXIT_CRITICAL(&pulse_mux);
  return length;
}

void FakeSecplus2::setup() {
  uart_config_t cfg = {};
  cfg.baud_rate = 9600;
  cfg.data_bits = UART_DATA_8_BITS;
  cfg.parity = UART_PARITY_DISABLE;
  cfg.stop_bits = UART_STOP_BITS_1;
  cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  cfg.source_clk = UART_SCLK_DEFAULT;
  // Up to one event per byte (the threshold below): the queue must outlast the buffer to report an overflow
  ESP_ERROR_CHECK(uart_driver_install(PORT, 512, 0, 528, &this->rx_events_, 0));
  ESP_ERROR_CHECK(uart_param_config(PORT, &cfg));
  ESP_ERROR_CHECK(uart_set_rx_full_threshold(PORT, 1));  // with more, the receiver stalled after a quiet time
  // ratgdo inverts its line (a transistor on the real board), so the fake does too: idle pads read low
  ESP_ERROR_CHECK(uart_set_line_inverse(PORT, UART_SIGNAL_TXD_INV | UART_SIGNAL_RXD_INV));
  ESP_ERROR_CHECK(uart_set_pin(PORT, this->tx_, this->rx_, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
  gpio_pulldown_en((gpio_num_t) this->rx_);
  gpio_set_intr_type((gpio_num_t) this->rx_, GPIO_INTR_ANYEDGE);
  ESP_ERROR_CHECK(gpio_install_isr_service(0));
  ESP_ERROR_CHECK(gpio_isr_handler_add((gpio_num_t) this->rx_, pulse_isr, (void *) (intptr_t) this->rx_));
  this->door_pref_ = global_preferences->make_preference<SavedDoor>(fnv1_hash("fake_secplus2_door_dir"), true);
  SavedDoor saved{};
  if (this->door_pref_.load(&saved) && saved.door >= 1 && saved.door <= 3) {
    this->pos_ms_ = saved.pos_ms;  // for STOPPED; the ends set their own
    this->last_dir_ = saved.last_dir;
    this->apply_door_(saved.door);
  }
  ESP_LOGI(TAG, "fake Security+ 2.0 opener on TX=%d RX=%d, door %s", this->tx_, this->rx_, door_name(this->door_));
}

bool FakeSecplus2::line_busy_() {
  // ratgdo's preamble holds its pad high for 1.3 ms; a packet in flight is a busy line too
  if (this->rx_n_ > 0)
    return true;
  for (int i = 0; i < 5; i++) {
    if (gpio_get_level((gpio_num_t) this->rx_))
      return true;
    ets_delay_us(100);
  }
  return false;
}

Sent FakeSecplus2::send_(uint16_t cmd, uint8_t nibble, uint8_t byte1, uint8_t byte2) {
  this->line_was_busy_ = this->noise_ms_ != 0 || this->line_busy_();
  if (this->line_was_busy_)
    return Sent::BUSY;
  uint64_t fixed = ((uint64_t) (cmd & ~0xff) << 24) | this->client_id_;
  uint32_t data = ((uint32_t) byte2 << 24) | ((uint32_t) byte1 << 16) | ((uint32_t) (nibble & 0xf) << 8) | (cmd & 0xff);
  uint8_t packet[19];
  uint32_t rolling = this->rolling_;
  this->rolling_ = (this->rolling_ + 1) & 0xfffffff;
  if (encode_wireline(rolling, fixed, data, packet) < 0) {
    ESP_LOGE(TAG, "encode failed: cmd=%03x not sent", cmd);
    return Sent::FAILED;
  }
  const uint32_t start = millis();
  // Preamble as ratgdo sends it: pad high (wire low) 1.3 ms, then 130 us idle
  gpio_set_level((gpio_num_t) this->tx_, 1);
  esp_rom_gpio_connect_out_signal(this->tx_, SIG_GPIO_OUT_IDX, false, false);
  ets_delay_us(1300);
  gpio_set_level((gpio_num_t) this->tx_, 0);
  ets_delay_us(130);
  esp_rom_gpio_connect_out_signal(this->tx_, U1TXD_OUT_IDX, false, false);
  const int written = uart_write_bytes(PORT, (const char *) packet, sizeof(packet));
  const esp_err_t done = uart_wait_tx_done(PORT, pdMS_TO_TICKS(100));
  if (written != (int) sizeof(packet) || done != ESP_OK) {
    ESP_LOGE(TAG, "TX failed: cmd=%03x wrote %d of %u bytes, %s", cmd, written, (unsigned) sizeof(packet),
             esp_err_to_name(done));
    return Sent::FAILED;
  }
  char re[16] = "";
  if (this->replying_to_ != NO_QUERY)
    snprintf(re, sizeof(re), " re=%u", (unsigned) this->replying_to_);
  // t: when the packet began; scripts/lost_replies.py reads these lines
  ESP_LOGI(TAG, "TX rc=%u cmd=%03x nib=%u b1=%02x b2=%02x t=%u%s", (unsigned) rolling, cmd, nibble, byte1, byte2,
           (unsigned) start, re);
  return Sent::OK;
}

Sent FakeSecplus2::send_status_(uint8_t door) {
  return this->send_(0x081, door, STATUS_BEAM_CLEAR, (uint8_t) ((this->light_ << 1) | this->lock_));
}

int32_t FakeSecplus2::pos_now_() {
  if (this->moving_ == 0)
    return this->pos_ms_;
  int32_t p = this->pos_ms_ + this->moving_ * (int32_t) (millis() - this->move_t0_);
  return std::max<int32_t>(0, std::min<int32_t>(this->travel_ms_, p));
}

// The model follows every door state the fake reports
void FakeSecplus2::apply_door_(uint8_t door) {
  this->pos_ms_ = this->pos_now_();
  this->move_t0_ = millis();
  this->door_ = door;
  this->pending_start_ = false;
  if (door == 4 || door == 5) {
    this->moving_ = door == 4 ? 1 : -1;
    this->last_dir_ = this->moving_;
  } else {
    this->moving_ = 0;
    if (door == 1)
      this->pos_ms_ = this->travel_ms_;
    else if (door == 2)
      this->pos_ms_ = 0;
    this->save_door_();
  }
}

void FakeSecplus2::save_door_() {
  // Not in the reply path: the flash write holds the loop for some ms
  this->set_timeout("save", 1000, [this]() {
    if (this->moving_ != 0)
      return;  // saved again where it stops
    SavedDoor saved{this->pos_ms_, this->door_, this->last_dir_};
    if (!this->door_pref_.save(&saved) || !global_preferences->sync())
      ESP_LOGW(TAG, "door state not saved; a reset brings back an older one");
  });
}

Ev *FakeSecplus2::schedule_(uint32_t delay, EvKind kind, uint8_t a, uint8_t b, bool door) {
  for (auto &ev : this->evs_) {
    if (ev.kind == EV_NONE) {
      ev = Ev{millis() + delay, kind, a, b, door, 0, false, 0, 0, this->answering_};
      return &ev;
    }
  }
  ESP_LOGW(TAG, "event queue full");
  return nullptr;
}

bool FakeSecplus2::schedule_packet_(uint32_t delay, uint16_t cmd, uint8_t byte1, uint8_t byte2) {
  Ev *ev = this->schedule_(delay, EV_PACKET, byte1, byte2, false);
  if (ev != nullptr)
    ev->cmd = cmd;
  return ev != nullptr;
}

bool FakeSecplus2::ttc_count_ev_(uint32_t delay, EvKind kind, uint16_t cmd, uint8_t a, uint8_t b) {
  Ev *ev = this->schedule_(delay, kind, a, b, false);
  if (ev == nullptr)
    return false;
  ev->cmd = cmd;
  ev->gen = this->ttc_gen_;
  return true;
}

void FakeSecplus2::ttc_end_count_() {
  this->ttc_phase_ = 0;
  if (++this->ttc_gen_ == 0)
    this->ttc_gen_ = 1;
}

void FakeSecplus2::cancel_plan() {
  for (auto &ev : this->evs_) {
    if (ev.door)
      ev.kind = EV_NONE;
  }
  this->pending_start_ = false;
}

void FakeSecplus2::ignore_presses(int presses) {
  if (presses < 0 || presses > 100) {
    ESP_LOGE(TAG, "VOID: ignore_presses: %d is not 0 to 100", presses);
    return;
  }
  this->end_ignore_();
  this->ignore_ = presses;
  ESP_LOGI(TAG, "ignoring the next %d presses", presses);
}

void FakeSecplus2::end_ignore_() {
  if (this->ignore_ != 0)
    ESP_LOGW(TAG, "VOID: %d presses to ignore never came", this->ignore_);
  this->ignore_ = 0;
}

void FakeSecplus2::noise(int ms) {
  if (ms < 1 || ms > 60000 || this->noise_ms_ != 0) {
    ESP_LOGE(TAG, "VOID: noise: %d ms refused, 1 to 60000 and one at a time", ms);
    return;
  }
  this->noise_ms_ = ms;
  this->noise_start_ = millis();
  this->noise_gaps_ = 0;
  this->noise_fill_();
  ESP_LOGI(TAG, "NOISE start, %d ms", ms);
}

// The FIFO holds 128 bytes (133 ms) and every loop tops it up, so it runs dry only if a loop takes longer.
// No byte leaves the line quiet for the 1.3 ms ratgdo waits for, and no three are a header
void FakeSecplus2::noise_fill_() {
  static const char BYTES[] = {0x00, 0x5a, 0x13, 0x24, 0x00, 0x36, 0x6d, 0x49};
  for (int n; (n = uart_tx_chars(PORT, BYTES + this->noise_at_, sizeof(BYTES) - this->noise_at_)) > 0;)
    this->noise_at_ = (this->noise_at_ + n) % sizeof(BYTES);
}

void FakeSecplus2::noise_loop_() {
  if (this->noise_ms_ == 0)
    return;
  if (uart_wait_tx_done(PORT, 0) == ESP_OK)
    this->noise_gaps_++;
  if (millis() - this->noise_start_ < this->noise_ms_) {
    this->noise_fill_();
    return;
  }
  uart_wait_tx_done(PORT, pdMS_TO_TICKS(200));
  if (this->noise_gaps_ != 0) {
    ESP_LOGW(TAG, "VOID: the noise of %u ms went quiet %u times", (unsigned) this->noise_ms_,
             (unsigned) this->noise_gaps_);
  } else {
    ESP_LOGI(TAG, "NOISE end, no gaps, %u ms", (unsigned) this->noise_ms_);
  }
  this->noise_ms_ = 0;
}

void FakeSecplus2::end_case() {
  this->end_ignore_();
  if (this->noise_ms_ != 0) {
    this->noise_ms_ = 0;
    uart_wait_tx_done(PORT, pdMS_TO_TICKS(200));  // the bytes that are still in the FIFO
    ESP_LOGW(TAG, "VOID: the noise still ran at the case's end");
  }
  if (this->held_)
    ESP_LOGW(TAG, "UNPAIRED: DOOR %s press rc=%u never released by the case's end", ACTIONS[this->held_action_],
             (unsigned) this->held_rolling_);
  this->held_ = false;
  ESP_LOGI(TAG, "CASE OVER");  // always, and last: the driver waits for it
}

void FakeSecplus2::ratgdo_reset() {
  unsigned dropped = 0;
  for (auto &ev : this->evs_) {
    if (ev.kind != EV_NONE && ev.reply_to != NO_QUERY) {
      ev.kind = EV_NONE;
      dropped++;
    }
  }
  ESP_LOGI(TAG, "RATGDO RESET t=%u, %u pending replies dropped", (unsigned) millis(), dropped);
}

bool FakeSecplus2::fire_(Ev &ev) {
  if (ev.gen != 0 && ev.gen != this->ttc_gen_) {
    ESP_LOGI(TAG, "ttc: event %u (a=%02x) dropped: its count ended", ev.kind, ev.a);
    return true;
  }
  switch (ev.kind) {
    case EV_STATUS: {
      uint8_t door = ev.a == 0xff ? this->door_ : ev.a;
      const Sent sent = this->send_status_(door);
      if (sent == Sent::BUSY)
        return false;
      if (sent == Sent::FAILED)
        return true;  // the door model stays where the last packet that went out left it
      if (ev.a != 0xff)
        this->apply_door_(door);
      ESP_LOGI(TAG, "STATUS door=%s sent", door_name(door));
      return true;
    }
    case EV_ARRIVE: {
      const Sent sent = this->send_status_(ev.a);
      if (sent == Sent::BUSY)
        return false;
      if (sent == Sent::FAILED)
        return true;
      this->apply_door_(ev.a);
      ESP_LOGI(TAG, "STATUS door=%s sent (arrived)", door_name(ev.a));
      return true;
    }
    case EV_MOTOR: {
      if (ev.a && this->moving_ == 0 && !this->pending_start_)
        return true;  // the repeat ends with the move
      const Sent sent = this->send_(0x284, 0, 0, 0);
      if (sent == Sent::BUSY)
        return false;
      if (sent == Sent::OK)
        ESP_LOGI(TAG, "MOTOR_ON sent");
      if (ev.a && this->moving_ != 0) {
        ev.due = millis() + (this->moving_ > 0 ? 5000 : 6500);  // repeats while the door moves
        return false;
      }
      return true;
    }
    case EV_OPENINGS:
      return this->send_(0x48c, 0, this->openings_ >> 8, this->openings_ & 0xff) != Sent::BUSY;
    case EV_PAIRED: {
      static const uint8_t counts[] = {3, 2, 0, 1, 0};
      return this->send_(0x308, ev.a, 0, counts[ev.a < 5 ? ev.a : 0]) != Sent::BUSY;
    }
    case EV_PACKET:
      return this->send_(ev.cmd, 1, ev.a, ev.b) != Sent::BUSY;
    case EV_TTC_STATE:
      return this->send_(0x0a1, 1, ev.a ? ev.a : this->ttc_state_(), 0) != Sent::BUSY;
    case EV_TTC_START:
      if (this->ttc_on_() && !this->ttc_hold_ && this->ttc_phase_ == 0)
        this->ttc_start_(0);
      return true;
    default:
      return true;
  }
}

void FakeSecplus2::loop() {
  this->read_();
  const uint32_t now = millis();
  if (this->held_ && now - this->held_ms_ > RELEASE_WAIT_MS) {
    // report it now, in the case that sent it, not at the next packet
    ESP_LOGW(TAG, "UNPAIRED: DOOR %s press rc=%u never released", ACTIONS[this->held_action_],
             (unsigned) this->held_rolling_);
    this->held_ = false;
  }
  this->noise_loop_();
  this->ttc_loop_(now);
  for (auto &ev : this->evs_) {
    if (ev.kind != EV_NONE && (int32_t) (now - ev.due) >= 0) {
      Ev copy = ev;
      this->line_was_busy_ = false;
      this->replying_to_ = ev.reply_to;
      bool done = this->fire_(ev);
      if (!done && this->line_was_busy_) {
        // ratgdo keeps the line busy: say so once per event if that holds it back over 500 ms
        if (ev.blocked_since == 0)
          ev.blocked_since = now | 1;
        else if (!ev.blocked_warned && now - ev.blocked_since > 500) {
          ESP_LOGW(TAG, "event %u (a=%u) held back %u ms by a busy line", ev.kind, ev.a,
                   (unsigned) (now - ev.blocked_since));
          ev.blocked_warned = true;
        }
      } else {
        if (ev.blocked_warned)
          ESP_LOGW(TAG, "event %u (a=%u) went out after %u ms on a busy line", ev.kind, ev.a,
                   (unsigned) (now - ev.blocked_since));
        ev.blocked_since = 0;
        ev.blocked_warned = false;
      }
      if (done) {
        if (ev.kind == copy.kind && ev.due == copy.due)
          ev.kind = EV_NONE;
      }
      this->read_();
    }
  }
}

void FakeSecplus2::read_() {
  uart_event_t ev;
  while (xQueueReceive(this->rx_events_, &ev, 0) == pdTRUE) {
    // the driver drops the bytes; the parser resyncs on its own
    if (ev.type == UART_FIFO_OVF || ev.type == UART_BUFFER_FULL)
      ESP_LOGW(TAG, "RX overflow (event %d), bytes lost", (int) ev.type);
  }
  uint8_t b;
  while (uart_read_bytes(PORT, &b, 1, 0) == 1) {
    this->rx_last_ms_ = millis();
    if (this->rx_n_ == 0) {
      this->rx_skip_++;
      this->rx_sync_ = ((this->rx_sync_ << 8) | b) & 0xffffff;
      if (this->rx_sync_ == 0x550100) {
        const uint32_t skipped = this->rx_skip_ - 3;
        if (skipped > RX_PREAMBLE_BYTES)
          ESP_LOGW(TAG, "RX skipped %u bytes before sync", (unsigned) skipped);
        this->rx_skip_ = 0;
        this->rx_buf_[0] = 0x55;
        this->rx_buf_[1] = 0x01;
        this->rx_buf_[2] = 0x00;
        this->rx_n_ = 3;
        this->rx_pulse_us_ = take_pulse();
      }
      continue;
    }
    this->rx_buf_[this->rx_n_++] = b;
    if (this->rx_n_ == 19) {
      this->rx_n_ = 0;
      this->rx_sync_ = 0;
      uint32_t rolling = 0, data = 0;
      uint64_t fixed = 0;
      if (decode_wireline(this->rx_buf_, &rolling, &fixed, &data) < 0) {
        ESP_LOGW(TAG, "RX decode failed pulse=%u", (unsigned) this->rx_pulse_us_);
        continue;
      }
      this->handle_(rolling, fixed, data);
      this->answering_ = NO_QUERY;
    }
  }
  if (millis() - this->rx_last_ms_ > 100) {
    take_pulse(100);  // the packet after it was lost
    if (this->rx_n_ > 0) {
      ESP_LOGW(TAG, "RX partial packet dropped (%d bytes) pulse=%u", this->rx_n_, (unsigned) this->rx_pulse_us_);
      this->rx_n_ = 0;
    } else if (this->rx_skip_ > 0) {
      // one report per idle gap, not per byte: a packet whose header was lost lands here
      if (this->rx_skip_ > RX_PREAMBLE_BYTES)
        ESP_LOGW(TAG, "RX skipped %u bytes with no sync", (unsigned) this->rx_skip_);
      this->rx_skip_ = 0;
      this->rx_sync_ = 0;
    }
  }
}

void FakeSecplus2::handle_(uint32_t rolling, uint64_t fixed, uint32_t data) {
  const uint16_t cmd = ((fixed >> 24) & 0xf00) | (data & 0xff);
  data &= ~0xf000;
  const uint8_t nibble = (data >> 8) & 0xf;
  const uint8_t byte1 = (data >> 16) & 0xff;
  const uint8_t byte2 = (data >> 24) & 0xff;
  const uint32_t id = (uint32_t) fixed;
  if (cmd == 0x280) {
    const uint8_t action = nibble & 3;
    ESP_LOGI(TAG, "RX rc=%u id=%08x DOOR %s %s t=%u pulse=%u", (unsigned) rolling, (unsigned) id, ACTIONS[action],
             (byte1 & 1) ? "press" : "release", (unsigned) millis(), (unsigned) this->rx_pulse_us_);
    // a release acts only on the press just before it: same action, rolling code and client id
    if (byte1 & 1) {
      if (this->held_)
        ESP_LOGW(TAG, "UNPAIRED: DOOR %s press rc=%u came while DOOR %s rc=%u was held", ACTIONS[action],
                 (unsigned) rolling, ACTIONS[this->held_action_], (unsigned) this->held_rolling_);
      this->held_ = true;
      this->held_action_ = action;
      this->held_rolling_ = rolling;
      this->held_id_ = id;
      this->held_ms_ = millis();
      this->held_ignored_ = this->ignore_ > 0;
      return;
    }
    if (!this->held_ || this->held_action_ != action || this->held_rolling_ != rolling || this->held_id_ != id) {
      if (this->held_)
        ESP_LOGW(TAG, "UNPAIRED: DOOR %s rc=%u let go, but DOOR %s rc=%u was held; ignored", ACTIONS[action],
                 (unsigned) rolling, ACTIONS[this->held_action_], (unsigned) this->held_rolling_);
      else
        ESP_LOGW(TAG, "UNPAIRED: DOOR %s rc=%u let go with no press held; ignored", ACTIONS[action],
                 (unsigned) rolling);
      this->held_ = false;
      return;
    }
    this->held_ = false;
    if (this->held_ignored_) {
      // counted here: a press whose release was lost was not missed as a whole
      if (this->ignore_ > 0)
        this->ignore_--;
      ESP_LOGI(TAG, "IGNORED: DOOR %s rc=%u, its press and its release", ACTIONS[action], (unsigned) rolling);
      return;
    }
    this->door_action_(action);
    return;
  }
  ESP_LOGI(TAG, "RX rc=%u id=%08x cmd=%03x nib=%u b1=%02x b2=%02x t=%u pulse=%u", (unsigned) rolling, (unsigned) id,
           cmd, nibble, byte1, byte2, (unsigned) millis(), (unsigned) this->rx_pulse_us_);
  if (is_query(cmd))
    this->answering_ = rolling;
  if (this->held_) {
    // the release must come right after its press
    ESP_LOGW(TAG, "UNPAIRED: cmd=%03x came while DOOR %s rc=%u was held; the press is dropped", cmd,
             ACTIONS[this->held_action_], (unsigned) this->held_rolling_);
    this->held_ = false;
  }
  bool queued = true;
  switch (cmd) {
    case 0x080:  // GET_STATUS
      queued = this->schedule_(this->status_reply_ms_, EV_STATUS, 0xff, 0, false);
      break;
    case 0x48b:  // GET_OPENINGS
      queued = this->schedule_(170, EV_OPENINGS, 0, 0, false);
      break;
    case 0x307:  // GET_PAIRED_DEVICES
      queued = this->schedule_(150, EV_PAIRED, nibble, 0, false);
      break;
    case 0x281:  // LIGHT
      this->light_ = nibble == 2 ? !this->light_ : (nibble & 1);
      queued = this->schedule_(300, EV_STATUS, 0xff, 0, false);
      break;
    case 0x18c:  // LOCK
      this->lock_ = nibble == 2 ? !this->lock_ : (nibble & 1);
      queued = this->schedule_(300, EV_STATUS, 0xff, 0, false);
      break;
    case 0x0a0:  // TTC_GET_STATE
    case 0x0a1:  // TTC_STATE
    case 0x400:  // TTC_GET_LIMIT
    case 0x402:  // TTC_SET_LIMIT
    case 0x408:  // TTC_ACTION
    case 0x409:  // TTC_GET_COUNTDOWN
      this->handle_ttc_(id, cmd, byte1, byte2);
      return;
    default:
      break;
  }
  if (!queued)
    ESP_LOGE(TAG, "reply to cmd=%03x dropped (event queue full)", cmd);
}

// A plan goes in whole or not at all
bool FakeSecplus2::plan_ok_(bool queued, const char *what) {
  if (queued)
    return true;
  this->cancel_plan();
  ESP_LOGE(TAG, "model: %s plan dropped (event queue full)", what);
  return false;
}

void FakeSecplus2::start_move_(bool opening) {
  this->cancel_plan();
  this->pending_start_ = true;
  this->pending_close_ = !opening;
  uint32_t r = this->react_ms_;
  int32_t pos = this->pos_now_();
  if (opening && this->moving_ < 0) {
    r += TURN_MS;
    pos = std::max<int32_t>(0, pos - (int32_t) r);  // it goes on down until then
  }
  const int32_t left = opening ? this->travel_ms_ - pos : pos;
  const bool queued = this->schedule_(r, EV_STATUS, opening ? 4 : 5, 0, true) &&
                      this->schedule_(r + (opening ? 900 : 6200), EV_MOTOR, 1, 0, true) &&
                      this->schedule_(r + std::max<int32_t>(left, 500), EV_ARRIVE, opening ? 1 : 2, 0, true);
  if (!this->plan_ok_(queued, opening ? "OPEN" : "CLOSE"))
    return;
  if (opening && this->door_ == 2)
    this->openings_++;
  if (opening && !this->schedule_(r + std::max<int32_t>(left, 500) -
                                      std::min<int32_t>(std::max<int32_t>(left, 500), TTC_START_BEFORE_OPEN_MS),
                                  EV_TTC_START, 0, 0, true))
    ESP_LOGE(TAG, "model: auto close start dropped (event queue full)");
  if (this->ttc_phase_ == 2 || (!opening && this->ttc_phase_ == 1))
    this->ttc_stop_(TTC_READY, 0);  // a press ends the closing alert; a close ends the count
  ESP_LOGI(TAG, "model: %s from pos %d ms", opening ? "opening" : "closing", (int) pos);
}

// An Open while the Close before it has not moved the door yet: the opener takes it, and never reports CLOSING
void FakeSecplus2::turn_at_top_() {
  this->cancel_plan();
  this->pending_start_ = true;
  this->pending_close_ = false;
  const uint32_t r = this->react_ms_ + TURN_MS;
  if (this->plan_ok_(
          this->schedule_(r, EV_STATUS, 4, 0, true) && this->schedule_(r + TOP_STOP_MS, EV_STATUS, 3, 0, true), "OPEN"))
    ESP_LOGI(TAG, "model: OPEN before the CLOSE moved the door");
}

void FakeSecplus2::door_action_(uint8_t action) {
  if (!this->auto_)
    return;
  const bool moving = this->moving_ != 0 || this->pending_start_;
  if (action == 2) {  // TOGGLE
    if (moving)
      action = 3;
    else if (this->door_ == 2)
      action = 1;
    else if (this->door_ == 1)
      action = 0;
    else
      action = this->last_dir_ > 0 ? 0 : 1;
  }
  if (action == 3) {  // STOP
    if (this->pending_start_ && this->moving_ == 0) {
      // the press before it never got the motor going: the opener answers at the limit
      this->cancel_plan();
      if (!this->plan_ok_(this->schedule_(this->react_ms_, EV_STATUS, this->early_stop_reply_, 0, true), "STOP"))
        return;
      ESP_LOGI(TAG, "model: STOP before the motor started, answering %s", door_name(this->early_stop_reply_));
    } else if (this->moving_ != 0) {
      this->cancel_plan();
      if (!this->plan_ok_(this->schedule_(this->react_ms_, EV_STATUS, 3, 0, true), "STOP"))
        return;
      ESP_LOGI(TAG, "model: STOP while moving at pos %d ms", (int) this->pos_now_());
    } else {
      if (!this->plan_ok_(this->schedule_(this->react_ms_, EV_STATUS, 0xff, 0, true), "STOP"))
        return;
      ESP_LOGI(TAG, "model: STOP at rest, repeating %s", door_name(this->door_));
    }
    // a press ends the closing alert; a stopped move ends a count started just before OPEN
    if (this->ttc_phase_ == 2 || (moving && this->ttc_phase_ != 0))
      this->ttc_stop_(TTC_READY, 0);
    return;
  }
  const bool opening = action == 1;
  if (opening && this->door_ == 1 && this->pending_start_ && this->pending_close_) {
    this->turn_at_top_();
    return;
  }
  if ((opening && (this->door_ == 1 || this->moving_ > 0)) || (!opening && (this->door_ == 2 || this->moving_ < 0))) {
    ESP_LOGI(TAG, "model: %s ignored (door %s)", ACTIONS[action], door_name(this->door_));
    if (this->ttc_phase_ == 2)
      this->ttc_stop_(TTC_READY, 0);
    return;
  }
  this->start_move_(opening);
}

uint8_t FakeSecplus2::ttc_state_() const {
  if (!this->ttc_on_())
    return TTC_DISABLED;
  if (this->ttc_phase_ == 2)
    return TTC_CLOSING_ALERT;
  if (this->ttc_phase_ == 1)
    return TTC_COUNTING;
  return this->ttc_hold_ ? TTC_HOLDING : TTC_READY;
}

bool FakeSecplus2::ttc_answered_() const {
  return this->ttc_answer_mode_ == 1 || (this->ttc_answer_mode_ == 0 && this->ttc_wall_answered_);
}

// The countdown, the opener's own check and Counting, as the door reaches OPEN or a hold ends
void FakeSecplus2::ttc_start_(uint32_t delay) {
  const uint32_t t0 = millis() + delay;
  this->ttc_end_count_();  // a new count: anything left from the last one is stale
  this->ttc_phase_ = 1;
  this->ttc_wall_answered_ = false;
  this->ttc_near_check_ = false;
  this->ttc_zero_ms_ = t0 + (uint32_t) this->ttc_limit_ * TTC_MINUTE_MS / 60;
  this->ttc_counting_ms_ = t0 + TTC_COUNTING_MS;
  this->ttc_next_ms_ = t0 + TTC_MINUTE_MS;
  this->ttc_next_value_ = this->ttc_limit_ > 60 ? this->ttc_limit_ - 60 : 0;
  bool queued = this->ttc_count_ev_(delay, EV_PACKET, 0x40a, this->ttc_limit_ >> 8, this->ttc_limit_ & 0xff) &&
                this->ttc_count_ev_(delay + TTC_CHECK_MS, EV_PACKET, 0x0a0, 0, 0);
  if (queued && !this->ttc_skip_counting_report_)
    queued = this->ttc_count_ev_(delay + TTC_COUNTING_MS, EV_TTC_STATE, 0, TTC_COUNTING, 0);
  if (!queued)
    ESP_LOGE(TAG, "ttc: countdown start dropped (event queue full)");
  ESP_LOGI(TAG, "ttc: counting %us, zero in %u ms%s", this->ttc_limit_, (unsigned) (this->ttc_zero_ms_ - millis()),
           this->ttc_skip_counting_report_ ? " (no Counting report)" : "");
}

// The count ends without a close: report the state after it
void FakeSecplus2::ttc_stop_(uint8_t report, uint32_t delay) {
  this->ttc_end_count_();
  if (!this->schedule_(delay, EV_TTC_STATE, report, 0, false))
    ESP_LOGE(TAG, "ttc: state report dropped (event queue full)");
}

void FakeSecplus2::ttc_loop_(uint32_t now) {
  if (this->ttc_phase_ == 2) {
    if ((int32_t) (now - this->ttc_alert_end_ms_) < 0)
      return;
    this->ttc_stop_(TTC_READY, 0);
    if (this->door_ != 1 || this->moving_ != 0) {
      ESP_LOGW(TAG, "ttc: alert ended with the door not open and still; no close");
      return;
    }
    ESP_LOGI(TAG, "ttc: closing");
    this->start_move_(false);
    return;
  }
  if (this->ttc_phase_ != 1)
    return;
  if (this->ttc_next_value_ != 0 && (int32_t) (now - this->ttc_next_ms_) >= 0) {
    if (!this->ttc_count_ev_(0, EV_PACKET, 0x40a, this->ttc_next_value_ >> 8, this->ttc_next_value_ & 0xff))
      ESP_LOGE(TAG, "ttc: countdown dropped (event queue full)");
    this->ttc_next_value_ = this->ttc_next_value_ > 60 ? this->ttc_next_value_ - 60 : 0;
    this->ttc_next_ms_ += TTC_MINUTE_MS;
  }
  if (!this->ttc_near_check_ && !this->ttc_answered_() &&
      (int32_t) (now - (this->ttc_zero_ms_ - TTC_NEAR_CHECK_MS)) >= 0 &&
      (int32_t) (now - this->ttc_counting_ms_) >= 0) {  // short limits: not before the start sequence
    this->ttc_near_check_ = true;
    if (!this->ttc_count_ev_(0, EV_PACKET, 0x0a0, 0, 0))
      ESP_LOGE(TAG, "ttc: check dropped (event queue full)");
    ESP_LOGI(TAG, "ttc: check again before zero (not answered yet)");
  }
  if ((int32_t) (now - this->ttc_zero_ms_) < 0)
    return;
  // zero: the countdown twice, then the closing alert, or Disabled if no wall control answered
  const bool answered = this->ttc_answered_();
  if (!answered) {
    this->ttc_disabled_ = true;
    this->ttc_stop_(TTC_DISABLED, 155);  // first: the zeros below belong to the count after it
  }
  bool queued = this->ttc_count_ev_(0, EV_PACKET, 0x40a, 0, 0) && this->ttc_count_ev_(80, EV_PACKET, 0x40a, 0, 0);
  if (answered) {
    this->ttc_phase_ = 2;
    this->ttc_alert_end_ms_ = now + 155 + TTC_ALERT_MS;
    queued = queued && this->ttc_count_ev_(155, EV_TTC_STATE, 0, TTC_CLOSING_ALERT, 0);
    ESP_LOGI(TAG, "ttc: zero, answered: closing alert then close");
  } else {
    ESP_LOGI(TAG, "ttc: zero, never answered: auto close disabled, the door stays open");
  }
  if (!queued)
    ESP_LOGE(TAG, "ttc: zero reports dropped (event queue full)");
}

void FakeSecplus2::handle_ttc_(uint32_t id, uint16_t cmd, uint8_t byte1, uint8_t byte2) {
  bool queued = true;
  switch (cmd) {
    case 0x0a0:  // ratgdo's state query: the opener passes it on, then answers
      queued = this->schedule_packet_(20, 0x0a0, 0, 0) &&
               this->schedule_(TTC_REPLY_MS, EV_TTC_STATE, this->ttc_readback_state_, 0, false);
      if (this->ttc_readback_state_ != 0)
        ESP_LOGI(TAG, "ttc: read-back answered with %02x (set by hand)", this->ttc_readback_state_);
      this->ttc_readback_state_ = 0;
      break;
    case 0x0a1:
      if (byte1 == TTC_WALL_CONTROL_ACK && id != this->client_id_ && this->ttc_phase_ == 1) {
        this->ttc_wall_answered_ = true;
        ESP_LOGI(TAG, "ttc: check answered by id=%08x%s", (unsigned) id,
                 this->ttc_answer_mode_ == 2 ? " (ignored: answer mode never)" : "");
      }
      return;
    case 0x400:  // TTC_GET_LIMIT
      queued = this->ttc_limit_reply_();
      break;
    case 0x402:  // TTC_SET_LIMIT
      queued = this->ttc_set_reported_((byte1 << 8) | byte2);
      break;
    case 0x408:  // TTC_ACTION: 4 toggles hold, 5 turns auto close off
      if (byte1 == 0x05) {
        this->ttc_disabled_ = true;
        this->ttc_stop_(TTC_DISABLED, 120);
      } else if (byte1 == 0x04) {
        this->set_ttc_hold(!this->ttc_hold_);
      } else {
        ESP_LOGW(TAG, "ttc: action %02x ignored", byte1);
      }
      return;
    case 0x409: {  // TTC_GET_COUNTDOWN
      uint32_t left = 0;
      if (this->ttc_phase_ == 1 && (int32_t) (this->ttc_zero_ms_ - millis()) > 0)
        left = (this->ttc_zero_ms_ - millis()) * 60 / TTC_MINUTE_MS;
      queued = this->schedule_packet_(TTC_REPLY_MS, 0x40a, left >> 8, left & 0xff);
      break;
    }
    default:
      return;
  }
  if (!queued)
    ESP_LOGE(TAG, "reply to cmd=%03x dropped (event queue full)", cmd);
}

// TTC_LIMIT, unless the next one is to be lost
bool FakeSecplus2::ttc_limit_reply_() {
  if (this->ttc_drop_limit_reply_) {
    this->ttc_drop_limit_reply_ = false;
    ESP_LOGI(TAG, "ttc: limit reply dropped (set by hand)");
    return true;
  }
  return this->schedule_packet_(TTC_REPLY_MS, 0x401, this->ttc_limit_ >> 8, this->ttc_limit_ & 0xff);
}

void FakeSecplus2::set_ttc_limit(int seconds) {
  if (seconds < 0 || seconds > 0xffff) {
    ESP_LOGE(TAG, "set_ttc_limit: %d rejected", seconds);
    return;
  }
  this->ttc_limit_ = seconds;
  this->ttc_disabled_ = seconds == 0;
  ESP_LOGI(TAG, "ttc: limit %us", (unsigned) this->ttc_limit_);
  // Off ends a running count or alert; a new nonzero limit applies to the next count
  if (this->ttc_disabled_ && this->ttc_phase_ != 0) {
    this->ttc_end_count_();
    ESP_LOGI(TAG, "ttc: count ended by limit 0");
  }
}

// The limit, then TTC_LIMIT and the state, as the opener answers TTC_SET_LIMIT
bool FakeSecplus2::ttc_set_reported_(int seconds) {
  this->set_ttc_limit(seconds);
  return this->ttc_limit_reply_() && this->schedule_(TTC_REPLY_MS + 60, EV_TTC_STATE, 0, 0, false);
}

// A limit set at the opener (the API action): reported as after TTC_SET_LIMIT
void FakeSecplus2::set_ttc_limit_from_wall(int seconds) {
  if (!this->ttc_set_reported_(seconds))
    ESP_LOGE(TAG, "ttc: limit and state reports dropped (event queue full)");
}

// Hold stops a count (Holding); releasing it with the door open starts a new count
void FakeSecplus2::set_ttc_hold(bool hold) {
  if (hold == this->ttc_hold_) {
    ESP_LOGI(TAG, "ttc: hold already %s", hold ? "on" : "off");
    return;
  }
  this->ttc_hold_ = hold;
  ESP_LOGI(TAG, "ttc: hold %s", hold ? "on" : "off");
  if (!this->ttc_on_()) {
    this->ttc_stop_(TTC_DISABLED, 120);
  } else if (hold) {
    this->ttc_stop_(TTC_HOLDING, 120);
  } else if (this->door_ == 1 && this->moving_ == 0 && this->ttc_phase_ == 0) {
    this->ttc_start_(130);
  } else {
    this->ttc_stop_(TTC_READY, 120);
  }
}

void FakeSecplus2::set_ttc_readback_state(int state) {
  if (state < 0 || state > 0xff) {
    ESP_LOGE(TAG, "set_ttc_readback_state: %d rejected", state);
    return;
  }
  this->ttc_readback_state_ = state;
}

void FakeSecplus2::set_ttc_answer_mode(int mode) {
  if (mode < 0 || mode > 2) {
    ESP_LOGE(TAG, "set_ttc_answer_mode: %d rejected (0-2)", mode);
    return;
  }
  this->ttc_answer_mode_ = mode;
}

// the longest delay a timing setter takes (10 minutes)
static constexpr int MAX_MS = 600000;

static bool ms_ok(int ms, const char *what) {
  if (ms >= 0 && ms <= MAX_MS)
    return true;
  ESP_LOGE(TAG, "%s: %d rejected", what, ms);
  return false;
}

void FakeSecplus2::set_early_stop_reply(int door) {
  if (door != 2 && door != 3) {
    ESP_LOGE(TAG, "set_early_stop_reply: %d rejected", door);
    return;
  }
  this->early_stop_reply_ = door;
}

void FakeSecplus2::set_travel_ms(int ms) {
  if (ms_ok(ms, "set_travel_ms"))
    this->travel_ms_ = ms;
}

void FakeSecplus2::set_react_ms(int ms) {
  if (ms_ok(ms, "set_react_ms"))
    this->react_ms_ = ms;
}

void FakeSecplus2::set_status_reply_ms(int ms) {
  if (ms_ok(ms, "set_status_reply_ms"))
    this->status_reply_ms_ = ms;
}

static bool door_ok(int door, const char *what) {
  if (door >= 1 && door <= 5)
    return true;
  ESP_LOGE(TAG, "%s: door %d rejected (1-5)", what, door);
  return false;
}

void FakeSecplus2::report(int door) {
  if (!door_ok(door, "report"))
    return;
  this->cancel_plan();
  this->plan_ok_(this->schedule_(0, EV_STATUS, door, 0, true), "report");
}

void FakeSecplus2::set_door(int door) {
  if (!door_ok(door, "set_door"))
    return;
  this->cancel_plan();
  this->apply_door_(door);
  ESP_LOGI(TAG, "door set to %s (silent)", door_name(door));
}

void FakeSecplus2::motor_on() {
  if (!this->schedule_(0, EV_MOTOR, 0, 0, false))
    ESP_LOGE(TAG, "motor_on dropped (event queue full)");
}

void FakeSecplus2::set_auto(bool on) {
  this->auto_ = on;
  ESP_LOGI(TAG, "auto %s", on ? "on" : "off");
}

// A spec goes in whole or not at all: parsed and checked first, then planned through plan_ok_
void FakeSecplus2::play(const std::string &spec) {
  this->cancel_plan();
  struct Step {
    uint32_t ms;
    EvKind kind;
    uint8_t door;
  };
  Step steps[sizeof(this->evs_) / sizeof(this->evs_[0])];
  size_t n = 0;
  const char *const start = spec.c_str();
  const char *p = start;
  const char *error = nullptr;
  while (*p && !error) {
    const char *token = p;
    char *end;
    long ms = strtol(p, &end, 10);
    if (end == p || *end != ':' || ms < 0) {
      error = "malformed token";
      break;
    }
    p = end + 1;
    Step step{(uint32_t) ms, EV_MOTOR, 0};
    if (*p == 'M') {
      p++;
    } else {
      long d = strtol(p, &end, 10);
      if (end == p || d < 1 || d > 5) {
        error = "door nibble not 1-5";
        p = token;
        break;
      }
      p = end;
      step.kind = EV_STATUS;
      step.door = (uint8_t) d;
    }
    if (n == sizeof(steps) / sizeof(steps[0])) {
      error = "more steps than the event queue holds";
      p = token;
    } else if (*p && *p != ',') {
      error = "expected ','";
    } else {
      steps[n++] = step;
      if (*p)
        p++;
    }
  }
  if (error) {
    ESP_LOGE(TAG, "play: %s at offset %d in '%s'; spec rejected, nothing scheduled", error, (int) (p - start), start);
    return;
  }
  for (size_t i = 0; i < n; i++) {
    if (!this->plan_ok_(this->schedule_(steps[i].ms, steps[i].kind, steps[i].door, 0, true), "play"))
      return;
  }
  ESP_LOGI(TAG, "play scheduled '%s'", start);
}

}  // namespace esphome::fake_secplus2
